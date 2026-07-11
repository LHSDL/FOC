# RK3576 与 STM32 云台 UART 通信协议

## 1. 适用范围

本协议用于 RK3576 向 STM32F103 单轴 FOC 云台下发控制命令，并读取电机状态。

- 物理接口：USART3
- 串口参数：115200，8N1，无流控
- 正式运行时：RK3576 独占连接 STM32 UART
- 调试时：USB-TTL 独占连接 STM32 UART
- USB-TTL 与 RK3576 的 TX 不可同时接到 STM32 RX

STM32 保留原有 ASCII 调试命令；RK3576 正式控制使用本二进制协议。

## 2. 帧格式

```text
+------+-------+-----+-----+-----+---------+------+
| SOF0 | SOF1  | LEN | CMD | SEQ | PAYLOAD | CRC8 |
+------+-------+-----+-----+-----+---------+------+
| 0xAA | 0x55  | 1B  | 1B  | 1B  | 0~16 B  | 1B   |
+------+-------+-----+-----+-----+---------+------+
```

- `LEN`：从 `CMD` 到 PAYLOAD 末尾的字节数，最小为 2，即 `CMD + SEQ`。
- `SEQ`：请求序号。RK3576 每发一帧递增；STM32 的 ACK 和 STATUS 原样返回该序号。
- 多字节整数：小端序。
- 最大 PAYLOAD：16 字节。

### CRC8

CRC 覆盖范围为 `LEN`、`CMD`、`SEQ` 和 PAYLOAD，不包含 `0xAA 0x55` 与 CRC 自身。

```text
算法：CRC-8/ATM
多项式：0x07
初值：0x00
RefIn：false
RefOut：false
XorOut：0x00
```

CRC 错误、非法长度或不完整帧会被 STM32 直接丢弃，不返回 ACK，也不改变电机状态。

## 3. RK3576 到 STM32 的命令

| CMD | 名称 | 负载 | 说明 |
|---|---|---|---|
| `0x01` | `PING` | 无 | 链路连通性测试。 |
| `0x02` | `ENABLE` | `enable:u8` | `1` 使能电机，`0` 停止并关闭 EN。 |
| `0x03` | `VELOCITY` | `velocity_x10:i16` | 目标机械角速度，单位 `0.1 deg/s`。 |
| `0x04` | `ESTOP` | 无 | 立即停止并关闭 EN。 |
| `0x05` | `CLEAR_FAULT` | 无 | 清除故障锁存；FLT 必须为高。 |
| `0x06` | `GET_STATUS` | 无 | 请求当前状态。 |
| `0x07` | `ALIGN` | 无 | 执行一次非阻塞电角度对齐；仅 EN=0 时允许。 |

### 3.1 PING

```text
RK -> STM32: AA 55 02 01 SEQ CRC
STM32 -> RK: AA 55 03 80 SEQ RESULT CRC
```

### 3.2 ENABLE

负载为一个字节：

```text
00：调用 stop，关闭电机 EN
01：调用 start，使能电机
```

首次控制前需要执行一次 ALIGN：

```text
RK:    ALIGN，等待最终 ACK=0
RK:    ENABLE=1
RK:    周期发送 VELOCITY
```

ALIGN 只在用户明确确认机械安全后发送。对齐期间 STM32 临时使能电机、施加固定 d 轴电压约 1 秒；成功后自动关闭 EN。`zero_electric_angle` 仅当前上电有效，STM32 重启后必须重新 ALIGN。

### 3.3 VELOCITY

负载为小端有符号 16 位整数：

```text
velocity_deg_s = velocity_x10 / 10.0
```

示例：

```text
100.0 deg/s -> 1000 -> 0x03E8 -> 负载 E8 03
-30.0 deg/s -> -300 -> 0xFED4 -> 负载 D4 FE
```

规则：

- 必须先成功 `ENABLE=1`。
- 存在故障锁存或 EN 为 0 时，命令被拒绝。
- STM32 自动限制在 `VELOCITY_TARGET_MAX` 范围内。
- 正方向定义为 AS5600 角度增大方向；你当前实测为顺时针。
- `VELOCITY=0` 是正常静止命令：速度环输出最终回到零，但 EN 保持使能。

### 3.4 ESTOP

用于上位机主动急停：清空速度目标、速度环积分并关闭 EN。其效果与 ASCII `stop` 相同。

### 3.5 CLEAR_FAULT

FLT 低电平或故障锁存后，必须先排除驱动板故障，确认 FLT 回到高电平，再发送该命令。成功后仍需重新 `ENABLE=1`。

### 3.6 GET_STATUS

STM32 按顺序返回：

```text
ACK(成功) + STATUS
```

两个响应的 `SEQ` 都等于本次 GET_STATUS 请求的 `SEQ`。

### 3.7 ALIGN

```text
RK -> STM32: AA 55 02 07 SEQ CRC
STM32 -> RK: AA 55 03 80 SEQ RESULT CRC
```

示例，`SEQ=1`：

```text
发送: AA 55 02 07 01 BA
成功: AA 55 03 80 01 00 24
```

ALIGN 成功 ACK 是延迟响应：STM32 约保持 1000 ms 对齐电压，读取 AS5600 并计算零电角度，关闭 EN 后才返回 `RESULT=0`。对齐超时或 AS5600 读取失败时返回 `RESULT=6`。对齐期间 ENABLE、VELOCITY 和再次 ALIGN 返回 `RESULT=4`；ESTOP 会先返回原 ALIGN 的 `RESULT=6`，再返回 ESTOP 自己的 `RESULT=0`。

## 4. STM32 到 RK3576 的响应

| CMD | 名称 | 负载 |
|---|---|---|
| `0x80` | `ACK` | `result:u8` |
| `0x81` | `STATUS` | 固定 8 字节 |

### 4.1 ACK

| RESULT | 含义 |
|---|---|
| `0` | 成功 |
| `1` | FLT 引脚为低 |
| `2` | 故障锁存未清除 |
| `3` | 参数或负载长度非法 |
| `4` | 当前状态不允许，例如未使能时发送 VELOCITY |
| `5` | 未知命令 |
| `6` | ALIGN 超时、AS5600 读取失败或被 ESTOP/FLT 中止 |

### 4.2 STATUS

STATUS 的 PAYLOAD 固定为 8 字节：

| 偏移 | 字段 | 类型 | 单位 / 说明 |
|---:|---|---|---|
| 0~1 | `position_x10` | `int16` | 当前机械角度，`0.1 deg` |
| 2~3 | `velocity_x10` | `int16` | 实际机械角速度，`0.1 deg/s` |
| 4~5 | `target_velocity_x10` | `int16` | 当前目标机械角速度，`0.1 deg/s` |
| 6 | `mode` | `uint8` | 当前控制模式 |
| 7 | `flags` | `uint8` | 见下表 |

`mode` 取值：

```text
0: MODE_SPEED     开环 speed
1: MODE_POSITION  位置控制
2: MODE_TORQUE    固定 Uq 调试
3: MODE_VELOCITY  闭环速度控制
4: MODE_ALIGN     正在执行电角度对齐
```

`flags` 位定义：

| 位 | 掩码 | 含义 |
|---:|---:|---|
| bit0 | `0x01` | 电机 EN 已使能 |
| bit1 | `0x02` | FLT 为低 |
| bit2 | `0x04` | 故障锁存 |
| bit3 | `0x08` | 位于或超过下软限位 |
| bit4 | `0x10` | 位于或超过上软限位 |

## 5. 通信看门狗

STM32 对二进制 VELOCITY 命令实现了通信失联保护：

```text
成功接收 VELOCITY -> 刷新 200 ms 计时器
超过 200 ms 未收到成功 VELOCITY -> 自动 stop，关闭 EN
```

因此 RK3576 必须持续发送速度命令：

- 推荐频率：与视觉结果同步，约 30 Hz。
- 发送周期：约 33 ms，小于 200 ms。
- 目标静止时：仍发送 `VELOCITY=0`，不能停止发帧。
- RK 程序退出、串口断开或推理卡住时：STM32 自动停止电机。

## 6. RK3576 推荐控制流程

```text
1. 打开 UART，发送 PING，确认 ACK=0
2. 用户确认机械环境安全，发送 ALIGN，等待同一 SEQ 的最终 ACK=0
3. 发送 ENABLE=1，确认 ACK=0
4. 每一帧视觉结果计算目标角速度
5. 每约 33 ms 发送 VELOCITY
6. 按需发送 GET_STATUS 读取实际角度、速度与故障状态
7. 程序退出前发送 ESTOP；即使遗漏，200 ms 看门狗也会停车
```

第一阶段仅使用 X 轴：

```text
人脸框中心 x -> 像素偏差 -> 相机水平偏角 -> 目标角速度 -> VELOCITY
```

Y 轴当前不发送控制命令。

## 7. 已验证测试帧

以下为 `SEQ` 示例，CRC 已计算完成。

### PING，SEQ=1

```text
发送: AA 55 02 01 01 C4
成功: AA 55 03 80 01 00 24
```

### ENABLE=1，SEQ=2

```text
发送: AA 55 03 02 02 01 C1
成功: AA 55 03 80 02 00 1B
```

### VELOCITY=0，SEQ=4

```text
发送: AA 55 04 03 04 00 00 1E
成功: AA 55 03 80 04 00 65
```

### VELOCITY=30.0 deg/s，SEQ=8

```text
发送: AA 55 04 03 08 2C 01 B1
```

该帧必须周期性重复发送，间隔不能超过 200 ms。

### GET_STATUS，SEQ=6

```text
发送: AA 55 02 06 06 BA
ACK:  AA 55 03 80 06 00 4F
```

随后会收到：

```text
AA 55 0A 81 06 [8 字节状态负载] [CRC]
```

## 8. RK3576 编码注意事项

- 不要把 ASCII 文本和二进制控制帧混合发送。
- 接收端必须是流式解析：一次 `readAll()` 可能只得到半帧，也可能得到多帧或夹杂 STM32 调试文本。
- 仅当帧头、长度和 CRC 都正确时才处理 ACK 或 STATUS。
- 使用 `SEQ` 匹配请求与响应；不要假设每次串口读取只对应一个响应。
- 遇到 ACK 非 0 或 STATUS 的 FLT/故障标志置位时，停止发送非零 VELOCITY，并记录错误。
