# UART 非阻塞 FOC 对齐实现计划

> **供执行 Agent 使用：** 必须使用 `superpowers:subagent-driven-development` 或 `superpowers:executing-plans`，按任务逐项执行。

**目标：** 新增 UART `ALIGN (0x07)` 命令，以非阻塞状态机完成本次上电有效的电角度对齐，结束后自动关闭 EN 并发送延迟 ACK。

**总体结构：** `serial_protocol` 只新增命令常量；`main.c` 保存 ALIGN 的 SEQ 和状态，在已有 1 kHz 控制段推进对齐；`foc.c` 继续负责三相电压输出与故障停车。对齐期间通过 `MODE_ALIGN=4` 排斥 ENABLE 和 VELOCITY，但 GET_STATUS、FLT 和 ESTOP 继续可用。

**技术栈：** C11、STM32 HAL、TIM2 1 kHz 控制任务、AS5600、USART3 二进制协议。

## 全局约束

- `zero_electric_angle` 仅保存在 RAM，重启 STM32 后必须重新 ALIGN。
- ALIGN 只在 EN=0、FLT 为高、无故障锁存且未对齐中时接受。
- 对齐保持 `ALIGN_VOLTAGE` 1000 ms；1500 ms 未完成视为失败。
- 不在 UART ISR、协议分发函数或状态机中调用 `HAL_Delay`。
- 对齐结束或失败必须 PWM=0、速度目标=0、速度 PI 清零、EN=0。
- 对齐中 ESTOP 必须先回原 ALIGN 的 ACK=6，再回 ESTOP ACK=0。
- 不创建 Git commit，除非用户明确要求。

---

### 任务 1：扩展协议常量并锁定帧兼容性

**文件：**
- 修改：`Core/Inc/serial_protocol.h`
- 修改：`tests/test_serial_protocol.c`

**接口：**
- 新增 `#define SERIAL_CMD_ALIGN 0x07U`。
- 保持帧格式、CRC 和流式解析不变。

- [ ] **步骤 1：先写 ALIGN 帧编码测试**

在 `tests/test_serial_protocol.c` 增加：

```c
static void test_build_align_frame(void)
{
    uint8_t frame[8] = {0};
    uint8_t length = SerialProtocol_Build(SERIAL_CMD_ALIGN, 1U, 0, 0U,
                                          frame, sizeof(frame));
    assert(length == 6U);
    assert(frame[0] == 0xAAU && frame[1] == 0x55U);
    assert(frame[2] == 2U && frame[3] == SERIAL_CMD_ALIGN);
    assert(frame[4] == 1U && frame[5] == 0xBAU);
}
```

并在测试 `main()` 中调用。该测试在常量不存在时应编译失败。

- [ ] **步骤 2：运行主机测试确认 RED**

运行：

```powershell
powershell -ExecutionPolicy Bypass -File tests\run_serial_protocol_tests.ps1
```

预期：未实现 `SERIAL_CMD_ALIGN` 前编译失败。若当前电脑没有 `gcc`，记录工具链缺失；后续仍由用户在具备编译环境的机器上执行该测试。

- [ ] **步骤 3：新增命令常量并确认 GREEN**

在 `serial_protocol.h` 中 `SERIAL_CMD_GET_STATUS` 后增加：

```c
#define SERIAL_CMD_ALIGN              0x07U
```

运行相同测试。预期：协议编码测试通过；生成帧为 `AA 55 02 07 01 BA`。

### 任务 2：实现对齐状态与 1 kHz 非阻塞状态机

**文件：**
- 修改：`Core/Inc/foc.h`
- 修改：`Core/Src/main.c`

**接口：**
- 新增 `MODE_ALIGN 4`。
- 新增 `ALIGN_HOLD_MS 1000U` 与 `ALIGN_TIMEOUT_MS 1500U`。
- 新增 `static uint8_t alignStart(uint8_t seq)`、`static void alignUpdate(void)`、`static void alignFinish(uint8_t result)`。

- [ ] **步骤 1：先加入未实现状态机调用，确认 STM32 编译 RED**

在 1 kHz 控制段加入：

```c
if (control_mode == MODE_ALIGN)
    alignUpdate();
```

并在协议分发中为 `SERIAL_CMD_ALIGN` 添加：

```c
protocolSendAck(frame->seq, alignStart(frame->seq));
```

此步骤仅用于产生未定义函数的编译错误，随后立刻由步骤 2 替换为延迟 ACK 的正确实现。

- [ ] **步骤 2：定义状态与启动函数**

在 `main.c` 私有变量区新增：

```c
typedef enum { ALIGN_IDLE = 0, ALIGN_HOLD } AlignState;
static AlignState align_state = ALIGN_IDLE;
static uint8_t align_seq = 0U;
static uint32_t align_start_tick = 0U;
```

`alignStart(seq)` 按以下顺序检查：FLT 低返回 1 并调用 `motorFaultTrip()`；故障锁存返回 2；EN 已开或 `align_state != ALIGN_IDLE` 返回 4。成功时清零速度目标和 PI，撤销通信看门狗，设置 `control_mode=MODE_ALIGN`、`motor_enabled=1`、EN 高，调用 `setPhaseVoltage(0.0f, ALIGN_VOLTAGE, 0.0f)`，记录 `seq/tick`，设置 `ALIGN_HOLD`，并返回 0。

协议分发收到成功启动时不发送 ACK；仅在拒绝启动时立即回 ACK。这样成功 ACK 必定表示对齐已完成。

- [ ] **步骤 3：实现完成与失败收尾**

`alignFinish(result)` 必须执行：

```c
setPhaseVoltage(0.0f, 0.0f, 0.0f);
motorCommandStop();
control_mode = MODE_SPEED;
align_state = ALIGN_IDLE;
protocolSendAck(align_seq, result);
```

成功路径先读取 `AS5600_ReadRawAngle()`，若正常则更新 `current_position` 并计算：

```c
float mech_rad = current_position * (3.14159265f / 180.0f);
zero_electric_angle = normalizeAngle(-mech_rad * (float)MOTOR_POLE_PAIRS);
```

随后 `alignFinish(PROTOCOL_RESULT_OK)`。读取失败或超过 1500 ms 时 `alignFinish(PROTOCOL_RESULT_ALIGN_FAILED)`，其中 `PROTOCOL_RESULT_ALIGN_FAILED` 值为 `6U`。

- [ ] **步骤 4：在 1 kHz 任务推进状态机并验证硬件时序**

`alignUpdate()` 仅在 `ALIGN_HOLD` 下运行。若 `motor_fault_latched` 为真，失败结束；经过 1000 ms 时读取 AS5600 并成功结束；经过 1500 ms 仍未结束时失败结束。

在 CubeIDE 编译、烧录后发送 ALIGN 帧，预期电机保持对齐约 1 秒，最终 ACK=0，随后 EN 为低。

### 任务 3：处理对齐中的命令互斥和 ESTOP

**文件：**
- 修改：`Core/Src/main.c`

**接口：**
- `protocolProcessFrame()` 中识别 `MODE_ALIGN`。
- 新增 `static void alignAbortForEstop(void)`。

- [ ] **步骤 1：写对齐中拒绝命令的硬件验收帧**

在对齐保持的 1 秒内发送 ENABLE、VELOCITY 和第二个 ALIGN。预期均为 ACK=4；VELOCITY 不更新时间戳 `protocol_last_velocity_tick`。

- [ ] **步骤 2：实现互斥规则**

在 `SERIAL_CMD_ENABLE`、`SERIAL_CMD_VELOCITY` 和 `SERIAL_CMD_ALIGN` 分支最前面检查 `align_state != ALIGN_IDLE`。ENABLE 和 VELOCITY 返回 4；ALIGN 返回 4；GET_STATUS 不受影响。

- [ ] **步骤 3：实现 ESTOP 双 ACK 顺序**

在 `SERIAL_CMD_ESTOP` 分支：若 `align_state != ALIGN_IDLE`，先执行 `alignFinish(PROTOCOL_RESULT_ALIGN_FAILED)`，使其发送原 ALIGN SEQ 的 ACK=6；再调用 `motorCommandStop()` 并回复 ESTOP 当前 SEQ 的 ACK=0。普通非对齐状态的 ESTOP 行为不变。

- [ ] **步骤 4：验证故障和 ESTOP**

对齐过程中发送 ESTOP，检查收包顺序为 ALIGN ACK=6 后 ESTOP ACK=0，EN 立即为低。对齐中拉低 FLT，检查 EXTI 立即关 PWM/EN，主循环随后发出原 ALIGN ACK=6。

### 任务 4：更新协议文档和最终验证

**文件：**
- 修改：`RK3576_STM32_UART_PROTOCOL.md`
- 修改：`STM32_ALIGN_UART_PROTOCOL_EXTENSION.md`

- [ ] **步骤 1：更新主协议**

在命令表新增 `0x07 ALIGN`；ACK 结果表新增 `6=对齐失败或超时`；模式表新增 `4=MODE_ALIGN`；在启动流程中说明本次上电需要用户请求 ALIGN，成功后 EN 自动关闭。

- [ ] **步骤 2：对齐扩展文档与实现一致**

确认扩展文档明确：1000 ms 保持、1500 ms 超时、仅 RAM 有效、ESTOP 的双 ACK 顺序、GET_STATUS 的 `mode=4`。

- [ ] **步骤 3：最终检查**

运行：

```powershell
git diff --check
powershell -ExecutionPolicy Bypass -File tests\run_serial_protocol_tests.ps1
```

用户在 CubeIDE 编译并完成：成功对齐、拒绝 EN=1 对齐、对齐中 VELOCITY 拒绝、ESTOP 双 ACK、FLT 中断、重启后重新对齐六项测试。除非用户明确要求，不创建 Git commit。
