# UART 上下位机通信协议实现计划

> **供执行 Agent 使用：** 必须使用 `superpowers:subagent-driven-development`（推荐）或 `superpowers:executing-plans`，按任务逐项执行。每一步以复选框跟踪。

**目标：** 在 USART3 上新增带 CRC 校验的二进制控制协议，用于 RK3576 控制云台；保留现有 ASCII 串口调试命令。

**总体结构：** 将帧格式、CRC 和字节流解析放到独立的 `serial_protocol` 模块。UART 接收中断只解析并入队完整二进制帧；主循环再执行电机命令、发送 ACK/STATUS，并检查 200 ms 通信超时。将 `start`、`stop`、`clearfault` 和速度控制提取为公共安全入口，文本命令和二进制命令共用同一套逻辑。

**技术栈：** C11、STM32 HAL UART 中断接收、STM32CubeIDE、USART3（115200 8N1）、现有 FOC 控制模块。

## 全局约束

- USART3 是唯一串口；调试时 USB-TTL 独占，正式运行时 RK3576 独占，两路 TX 不可同时接到 STM32 RX。
- 保持现有 `start`、`stop`、`align`、`vel`、`status` 等 ASCII 命令的语法和行为。
- 二进制帧格式为 `AA 55 LEN CMD SEQ PAYLOAD CRC8`；`LEN` 覆盖 CMD、SEQ 和 PAYLOAD，范围为 2 至 18。
- CRC 使用 CRC-8/ATM：多项式 `0x07`、初值 `0x00`、输入输出不反射、xorout 为 `0x00`；覆盖范围为 LEN 到 PAYLOAD 最后一个字节。
- 速度单位为有符号 `0.1 deg/s`，最终仍受 `VELOCITY_TARGET_MAX` 限制。
- 只有真正生效的二进制 `VELOCITY` 命令才刷新 200 ms 看门狗；超时必须调用和 ASCII `stop` 完全相同的停车逻辑。
- `VELOCITY=0` 是正常速度目标，不是停车，也不关闭 EN。
- 二进制 `VELOCITY` 不允许隐式使能电机，必须先执行 `ENABLE=1`，FLT 锁存规则保持不变。
- UART ISR 内禁止发送串口数据、访问 I2C、调用 `HAL_Delay` 或执行 FOC 控制。
- 除非用户明确提出，不创建 Git commit。

---

## 文件划分

- 新建 `Core/Inc/serial_protocol.h`：帧常量、命令号、解析器结构和公开 API。
- 新建 `Core/Src/serial_protocol.c`：与 HAL 无关的 CRC、帧编码和流式解析。
- 新建 `tests/test_serial_protocol.c`：协议模块的主机侧断言测试。
- 新建 `tests/run_serial_protocol_tests.ps1`：使用主机 `gcc` 编译运行测试。
- 修改 `Core/Src/main.c`：UART 字节复用、二进制帧队列、统一命令入口、ACK/STATUS 和看门狗。
- 修改 `Core/Inc/foc.h`：仅在需要跨文件配置时加入 200 ms 超时宏。
- 修改 `AS5600_POSITION_DEBUG.md`：加入二进制协议和超时测试步骤。

### 任务 1：实现并测试纯协议模块

**文件：**
- 新建：`Core/Inc/serial_protocol.h`
- 新建：`Core/Src/serial_protocol.c`
- 新建：`tests/test_serial_protocol.c`
- 新建：`tests/run_serial_protocol_tests.ps1`

**对外接口：**
- `uint8_t SerialProtocol_Crc8(const uint8_t *data, uint8_t length)`
- `uint8_t SerialProtocol_Build(uint8_t cmd, uint8_t seq, const uint8_t *payload, uint8_t payload_length, uint8_t *output, uint8_t output_capacity)`
- `SerialProtocolFeedResult SerialProtocol_Feed(SerialProtocolParser *parser, uint8_t byte, SerialProtocolFrame *frame)`
- `SerialProtocol_Feed` 返回 `SERIAL_PROTOCOL_INPUT_TEXT`、`SERIAL_PROTOCOL_INPUT_CONSUMED` 或 `SERIAL_PROTOCOL_INPUT_FRAME`；只有最后一种会输出完整有效帧。

- [ ] **步骤 1：先写 CRC 与编码器的失败测试**

创建 `tests/test_serial_protocol.c`：

```c
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "serial_protocol.h"

static void test_crc8_atm_reference_vector(void)
{
    static const uint8_t text[] = "123456789";
    assert(SerialProtocol_Crc8(text, 9U) == 0xF4U);
}

static void test_build_velocity_frame(void)
{
    const uint8_t payload[] = { 0xB8U, 0x0BU }; /* +300.0 deg/s */
    uint8_t frame[24] = {0};
    uint8_t length = SerialProtocol_Build(SERIAL_CMD_VELOCITY, 0x31U,
                                          payload, 2U, frame, sizeof(frame));
    assert(length == 8U);
    assert(frame[0] == 0xAAU && frame[1] == 0x55U);
    assert(frame[2] == 4U);
    assert(frame[3] == SERIAL_CMD_VELOCITY);
    assert(frame[4] == 0x31U);
    assert(frame[5] == 0xB8U && frame[6] == 0x0BU);
    assert(frame[7] == SerialProtocol_Crc8(&frame[2], 5U));
}

int main(void)
{
    test_crc8_atm_reference_vector();
    test_build_velocity_frame();
    return 0;
}
```

- [ ] **步骤 2：运行测试并确认 RED 状态**

创建 `tests/run_serial_protocol_tests.ps1`：

```powershell
$ErrorActionPreference = 'Stop'
New-Item -ItemType Directory -Force -Path build\host-tests | Out-Null
gcc -std=c11 -Wall -Wextra -Werror `
  -ICore\Inc `
  tests\test_serial_protocol.c Core\Src\serial_protocol.c `
  -o build\host-tests\test_serial_protocol.exe
& build\host-tests\test_serial_protocol.exe
```

运行：`powershell -ExecutionPolicy Bypass -File tests\run_serial_protocol_tests.ps1`

预期：由于 `serial_protocol.h` 和相关符号尚不存在，编译失败。如果电脑没有主机 `gcc`，记录该限制，在有 MinGW/MSYS2 的电脑上运行同一份 C 测试；不得用 Python 重写一份协议来替代真实 C 测试。

- [ ] **步骤 3：实现 CRC 和帧编码**

创建 `Core/Inc/serial_protocol.h`：

```c
#ifndef SERIAL_PROTOCOL_H
#define SERIAL_PROTOCOL_H

#include <stdint.h>

#define SERIAL_PROTOCOL_SOF0          0xAAU
#define SERIAL_PROTOCOL_SOF1          0x55U
#define SERIAL_PROTOCOL_MAX_PAYLOAD   16U
#define SERIAL_PROTOCOL_MIN_LENGTH    2U
#define SERIAL_PROTOCOL_MAX_LENGTH    (SERIAL_PROTOCOL_MIN_LENGTH + SERIAL_PROTOCOL_MAX_PAYLOAD)

#define SERIAL_CMD_PING               0x01U
#define SERIAL_CMD_ENABLE             0x02U
#define SERIAL_CMD_VELOCITY           0x03U
#define SERIAL_CMD_ESTOP              0x04U
#define SERIAL_CMD_CLEAR_FAULT        0x05U
#define SERIAL_CMD_GET_STATUS         0x06U
#define SERIAL_CMD_ACK                0x80U
#define SERIAL_CMD_STATUS             0x81U

typedef struct {
    uint8_t cmd;
    uint8_t seq;
    uint8_t payload_length;
    uint8_t payload[SERIAL_PROTOCOL_MAX_PAYLOAD];
} SerialProtocolFrame;

typedef enum {
    SERIAL_PROTOCOL_INPUT_TEXT = 0,
    SERIAL_PROTOCOL_INPUT_CONSUMED,
    SERIAL_PROTOCOL_INPUT_FRAME
} SerialProtocolFeedResult;

typedef struct {
    uint8_t state;
    uint8_t length;
    uint8_t index;
    uint8_t data[SERIAL_PROTOCOL_MAX_LENGTH];
} SerialProtocolParser;

void SerialProtocol_Init(SerialProtocolParser *parser);
uint8_t SerialProtocol_Crc8(const uint8_t *data, uint8_t length);
uint8_t SerialProtocol_Build(uint8_t cmd, uint8_t seq, const uint8_t *payload,
                             uint8_t payload_length, uint8_t *output,
                             uint8_t output_capacity);
SerialProtocolFeedResult SerialProtocol_Feed(SerialProtocolParser *parser,
                                             uint8_t byte,
                                             SerialProtocolFrame *frame);
#endif
```

CRC 实现必须为：

```c
uint8_t SerialProtocol_Crc8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0U;
    while (length-- > 0U) {
        crc ^= *data++;
        for (uint8_t bit = 0U; bit < 8U; ++bit)
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1U) ^ 0x07U)
                                : (uint8_t)(crc << 1U);
    }
    return crc;
}
```

`SerialProtocol_Build` 在负载超过 16 字节、负载长度非零但指针为空、输出缓冲区不足时返回 0；有效时按顺序写 SOF、长度、命令、序号、负载和 CRC，并返回总帧长。

- [ ] **步骤 4：运行测试并确认 GREEN 状态**

运行：`powershell -ExecutionPolicy Bypass -File tests\run_serial_protocol_tests.ps1`

预期：进程退出码为 0，无断言输出。

- [ ] **步骤 5：补充解析器失败测试**

在 `tests/test_serial_protocol.c` 中增加：

```c
static void test_parser_emits_one_valid_frame(void)
{
    const uint8_t bytes[] = { 0xAAU, 0x55U, 4U, SERIAL_CMD_VELOCITY,
                              7U, 0x10U, 0x00U, 0x00U };
    uint8_t frame_bytes[sizeof(bytes)];
    SerialProtocolParser parser;
    SerialProtocolFrame decoded = {0};
    SerialProtocol_Init(&parser);
    memcpy(frame_bytes, bytes, sizeof(bytes));
    frame_bytes[7] = SerialProtocol_Crc8(&frame_bytes[2], 5U);
    for (uint8_t i = 0U; i < sizeof(frame_bytes) - 1U; ++i)
        assert(SerialProtocol_Feed(&parser, frame_bytes[i], &decoded) != SERIAL_PROTOCOL_INPUT_FRAME);
    assert(SerialProtocol_Feed(&parser, frame_bytes[7], &decoded) == SERIAL_PROTOCOL_INPUT_FRAME);
    assert(decoded.cmd == SERIAL_CMD_VELOCITY);
    assert(decoded.seq == 7U);
    assert(decoded.payload_length == 2U);
    assert(decoded.payload[0] == 0x10U && decoded.payload[1] == 0x00U);
}

static void test_parser_drops_bad_crc_and_recovers_text(void)
{
    const uint8_t bad[] = { 0xAAU, 0x55U, 2U, SERIAL_CMD_PING, 1U, 0x00U };
    SerialProtocolParser parser;
    SerialProtocolFrame decoded = {0};
    SerialProtocol_Init(&parser);
    for (uint8_t i = 0U; i < sizeof(bad); ++i)
        assert(SerialProtocol_Feed(&parser, bad[i], &decoded) != SERIAL_PROTOCOL_INPUT_FRAME);
    assert(SerialProtocol_Feed(&parser, (uint8_t)'s', &decoded) == SERIAL_PROTOCOL_INPUT_TEXT);
}
```

并在 `main` 中调用两个测试。此时测试应失败，直到解析器能正确输出有效帧并在 CRC 错误后复位。

- [ ] **步骤 6：实现流式解析器并确认 GREEN 状态**

解析器使用四个状态：等待 `SOF0`、等待 `SOF1`、读取 `LEN`、读取 `LEN` 个数据字节和 CRC。CRC 正确时：`data[0]` 写入 `frame->cmd`，`data[1]` 写入 `frame->seq`，其余写入负载，随后复位解析器并返回 `SERIAL_PROTOCOL_INPUT_FRAME`。解析器空闲且收到非 `SOF0` 字节时返回 `SERIAL_PROTOCOL_INPUT_TEXT`；长度和 CRC 错误均复位且不产生控制帧。

运行：`powershell -ExecutionPolicy Bypass -File tests\run_serial_protocol_tests.ps1`

预期：退出码为 0。

### 任务 2：在 USART3 接收中复用二进制帧和 ASCII 文本

**文件：**
- 修改：`Core/Src/main.c`

**接口：**
- 使用任务 1 的 `SerialProtocol_Feed`、`SerialProtocolParser`、`SerialProtocolFrame`。
- 新增 `static uint8_t binaryFramePop(SerialProtocolFrame *out)`，只由主循环取出完整帧。

- [ ] **步骤 1：添加 ASCII 共存测试**

向 `tests/test_serial_protocol.c` 增加：

```c
static void test_ascii_bytes_remain_text_around_binary_frame(void)
{
    const uint8_t ascii[] = { 'v', 'e', 'l', ' ', '0', '\\r' };
    SerialProtocolParser parser;
    SerialProtocolFrame decoded = {0};
    SerialProtocol_Init(&parser);
    for (uint8_t i = 0U; i < sizeof(ascii); ++i)
        assert(SerialProtocol_Feed(&parser, ascii[i], &decoded) == SERIAL_PROTOCOL_INPUT_TEXT);
}
```

在测试 `main` 中调用它，运行测试确认通过。

- [ ] **步骤 2：添加 ISR 到主循环的两帧队列**

在 `main.c` 引入 `serial_protocol.h`，并增加：

```c
#define BINARY_RX_QUEUE_SIZE 2U
static SerialProtocolParser protocol_parser;
static volatile uint8_t binary_rx_head;
static volatile uint8_t binary_rx_tail;
static SerialProtocolFrame binary_rx_queue[BINARY_RX_QUEUE_SIZE];
```

初始化 UART 接收前执行 `SerialProtocol_Init(&protocol_parser)`，并将 head/tail 清零。添加：

```c
static uint8_t binaryFramePop(SerialProtocolFrame *out)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (binary_rx_tail == binary_rx_head) {
        if (primask == 0U) __enable_irq();
        return 0U;
    }
    *out = binary_rx_queue[binary_rx_tail];
    binary_rx_tail = (uint8_t)((binary_rx_tail + 1U) % BINARY_RX_QUEUE_SIZE);
    if (primask == 0U) __enable_irq();
    return 1U;
}
```

- [ ] **步骤 3：修改 UART 接收回调**

在 `HAL_UART_RxCpltCallback` 中，先调用 `SerialProtocol_Feed(&protocol_parser, rx_byte, &decoded)`：

- 返回 `SERIAL_PROTOCOL_INPUT_FRAME` 时，队列未满才入队；队满时丢弃最新帧。
- 返回 `SERIAL_PROTOCOL_INPUT_TEXT` 时，才继续使用现有的 CR/LF 与可打印 ASCII 文本缓冲逻辑。
- 回调末尾仍只调用一次 `HAL_UART_Receive_IT`。

在回调前加注释：`/* ISR 只入队完整二进制帧，电机状态只允许在主循环改变。 */`

- [ ] **步骤 4：编译并进行共存验证**

在 STM32CubeIDE 编译 Debug 工程；预期无 `main.c` 和 `serial_protocol.c` 错误。使用 USB-TTL 发送 `status`，再用十六进制发送一个 CRC 错误的 `AA 55` 帧，然后再次发送 `status`。预期：两次文本状态均正常，错误帧不改变使能、控制模式或目标值。

### 任务 3：统一电机命令并处理二进制控制帧

**文件：**
- 修改：`Core/Src/main.c`

**接口：**
- `static uint8_t motorCommandStart(void)`
- `static void motorCommandStop(void)`
- `static uint8_t motorCommandClearFault(void)`
- `static uint8_t motorCommandVelocity(float velocity_deg_s)`
- `static void protocolSendAck(uint8_t seq, uint8_t result)`
- `static void protocolSendStatus(uint8_t seq)`
- `static void protocolProcessFrame(const SerialProtocolFrame *frame)`

ACK 结果码：`0=成功`、`1=FLT 低`、`2=故障锁存`、`3=参数非法`、`4=当前状态不允许`、`5=未知命令`。

- [ ] **步骤 1：先制造未实现分发函数的编译失败**

在现有 `if (rx_ready)` 前加入：

```c
SerialProtocolFrame frame;
while (binaryFramePop(&frame))
    protocolProcessFrame(&frame);
```

编译工程。预期：由于 `protocolProcessFrame` 尚未定义而失败。

- [ ] **步骤 2：提取共享安全命令入口**

将现有文本 `start`、`stop`、`clearfault`、`vel` 分支的真实状态修改提取到上述四个函数中。`motorCommandStop` 的最小内容为：

```c
static void motorCommandStop(void)
{
    motor_enabled = 0U;
    target_speed = 0.0f;
    current_speed = 0.0f;
    target_velocity = 0.0f;
    current_velocity_target = 0.0f;
    resetVelocityController();
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_RESET);
}
```

`motorCommandVelocity` 必须在未使能时返回 4、故障锁存时返回 2；成功时切入 `MODE_VELOCITY`，并用 `_constrain` 限制在 `±VELOCITY_TARGET_MAX`。文本命令调用这些入口，但保留原有的文本响应。

- [ ] **步骤 3：实现 ACK 和 STATUS 帧**

ACK 发送函数：

```c
static void protocolSendAck(uint8_t seq, uint8_t result)
{
    uint8_t payload[1] = { result };
    uint8_t bytes[8];
    uint8_t length = SerialProtocol_Build(SERIAL_CMD_ACK, seq, payload, 1U,
                                          bytes, sizeof(bytes));
    if (length != 0U)
        HAL_UART_Transmit(&huart3, bytes, length, 20U);
}
```

STATUS 负载固定为 8 字节：`position_x10:i16`、`velocity_dps_x10:i16`、`target_velocity_dps_x10:i16`、`mode:u8`、`flags:u8`。多字节字段使用小端序；flags 的 bit0=EN、bit1=FLT 低、bit2=故障锁存、bit3=下限、bit4=上限。浮点转 i16 前先限幅。

- [ ] **步骤 4：实现命令分发**

按以下规则实现 `protocolProcessFrame`：

- `PING`：负载必须为空，返回 ACK 成功。
- `ENABLE`：负载必须为 1 字节且仅允许 0 或 1；0 调 `motorCommandStop`，1 调 `motorCommandStart`。
- `VELOCITY`：负载必须为 2 字节，小端有符号 i16 解码后乘 `0.1f`，调用 `motorCommandVelocity`。
- `ESTOP`：空负载，调用停车并撤销看门狗。
- `CLEAR_FAULT`：空负载，调用 `motorCommandClearFault`。
- `GET_STATUS`：空负载，先回 ACK，再以相同 SEQ 回 STATUS。
- 未知命令：返回 ACK 结果 5；不改变电机状态。

速度值解码：

```c
int16_t wire_velocity = (int16_t)((uint16_t)frame->payload[0] |
                                  ((uint16_t)frame->payload[1] << 8U));
uint8_t result = motorCommandVelocity((float)wire_velocity * 0.1f);
protocolSendAck(frame->seq, result);
```

- [ ] **步骤 5：编译并验证安全规则**

使用 USB-TTL 十六进制模式验证：PING 返回结果 0；未 ENABLE 时发送 VELOCITY 返回结果 4；ENABLE=1 返回结果 0；手动执行一次 ASCII `align`；VELOCITY=0 返回成功且 EN 保持 1；ESTOP 后 ACK 成功且 ASCII `status` 显示 `en=0`。

### 任务 4：加入 200 ms 看门狗并完成联调文档

**文件：**
- 修改：`Core/Src/main.c`
- 修改：`Core/Inc/foc.h`（仅在超时宏需要跨文件时）
- 修改：`AS5600_POSITION_DEBUG.md`

**接口：**
- `#define UART_VELOCITY_TIMEOUT_MS 200U`
- `static uint32_t protocol_last_velocity_tick`
- `static uint8_t protocol_velocity_watchdog_armed`

- [ ] **步骤 1：先写超时验收步骤**

在 `AS5600_POSITION_DEBUG.md` 追加：

```markdown
## RK 串口协议超时测试

1. 二进制发送 `ENABLE=1`，确认 ACK 成功；手动执行一次 `align`。
2. 连续以 30 Hz 发送 `VELOCITY=0` 持续 1 秒，确认电机保持使能且不会触发停车。
3. 连续以 30 Hz 发送 `VELOCITY=100.0 deg/s`，确认速度闭环工作。
4. 停止发送全部二进制帧，计时确认 200 ms 后 EN 关闭。
5. 发送 `GET_STATUS`，确认 flags 的 EN 位为 0。
```

在看门狗实现前，第 4 步应失败，因为电机仍保持使能。

- [ ] **步骤 2：实现看门狗**

在控制参数附近定义 `UART_VELOCITY_TIMEOUT_MS 200U`。成功处理二进制 VELOCITY 后写入 `protocol_last_velocity_tick = HAL_GetTick()` 并置位 `protocol_velocity_watchdog_armed`。主循环在执行 1 kHz 控制任务前检查：

```c
if (protocol_velocity_watchdog_armed &&
    (uint32_t)(HAL_GetTick() - protocol_last_velocity_tick) > UART_VELOCITY_TIMEOUT_MS)
{
    protocol_velocity_watchdog_armed = 0U;
    motorCommandStop();
}
```

`motorCommandStop`、ESTOP 和 `ENABLE=0` 都必须撤销看门狗。ASCII `vel` 不启动看门狗，避免影响现有台架调试。

- [ ] **步骤 3：最终编译和硬件验收**

编译 STM32CubeIDE Debug 工程，执行文档中的五步测试。预期：步骤 1 至 3 正常；最后一个有效速度帧后 200 至 210 ms 内 EN 关闭；GET_STATUS 的 `flags & 0x01` 为 0。

再分别在电机禁用、`VELOCITY=100.0`、手动触发 FLT 三种状态下读取 STATUS，按以下规则核对：

```text
payload[0..1] = current_position * 10
payload[2..3] = measured_velocity * 10
payload[4..5] = target_velocity * 10
payload[6]    = control_mode
payload[7]    = EN | (FLT_LOW << 1) | (FAULT_LATCHED << 2) |
                (LOW_LIMIT << 3) | (HIGH_LIMIT << 4)
```

数值应与 ASCII `status` 对应字段一致，误差不超过协议规定的 0.1 单位。

- [ ] **步骤 4：最终检查点**

运行：

```powershell
powershell -ExecutionPolicy Bypass -File tests\run_serial_protocol_tests.ps1
git diff --check
git diff -- Core/Inc/serial_protocol.h Core/Src/serial_protocol.c Core/Src/main.c Core/Inc/foc.h AS5600_POSITION_DEBUG.md tests
```

预期：有主机 `gcc` 时协议测试通过；`git diff --check` 无空白错误；STM32CubeIDE Debug 编译通过；上述硬件验收全部通过。除非用户要求，不提交 Git。
