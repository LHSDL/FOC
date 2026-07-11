# UART FOC 对齐命令设计

## 目标

在现有 RK3576 到 STM32 的二进制 UART 协议中增加 `ALIGN (0x07)`。RK3576 仅在用户明确确认机械环境安全时请求对齐；STM32 非阻塞地施加固定 d 轴对齐电压、计算本次上电有效的 `zero_electric_angle`、自动关闭电机 EN，并在真正结束后返回最终 ACK。

## 协议

- 命令：`CMD=0x07`，无负载，帧中 `LEN=2`。
- 示例：`AA 55 02 07 01 BA`，其中 `SEQ=1`。
- 成功时仅在对齐结束后发送：`AA 55 03 80 01 00 24`。
- 复用 ACK 结果：0 成功、1 FLT 低、2 故障锁存、3 负载长度错误、4 状态不允许、5 未知命令。
- 新增结果 6：对齐运行失败或超时。

## 状态机

新增控制模式 `MODE_ALIGN=4` 和内部状态 `ALIGN_IDLE`、`ALIGN_HOLD`。状态机只在主循环的 1 kHz 控制任务中推进，不在 UART ISR 或命令分发函数中使用 `HAL_Delay`。

```text
ALIGN_IDLE
  -> 收到 ALIGN，检查条件
  -> 设置 MODE_ALIGN，临时打开 EN
  -> setPhaseVoltage(Uq=0, Ud=ALIGN_VOLTAGE, angle=0)
  -> ALIGN_HOLD，开始计时

ALIGN_HOLD
  -> 保持 1000 ms
  -> 读取 AS5600 原始角度
  -> zero_electric_angle = normalizeAngle(-mechanical_angle * pole_pairs)
  -> PWM=0，清空速度控制状态，关闭 EN
  -> 发送延迟 ACK=0，回到 ALIGN_IDLE
```

若 AS5600 读取失败、等待超时或任何中止动作发生，统一执行安全退出：三相 PWM 为 0、所有速度目标为 0、速度 PI 积分清零、EN 为低；随后发送 ACK=6。等待超时使用 1500 ms，避免状态机因异常时钟或逻辑错误永久占用电机。

`zero_electric_angle` 仅存在 RAM 中；STM32 重启后必须重新由用户触发 ALIGN，不写入 Flash。

## 准入与互斥

接收 ALIGN 时必须满足：

- FLT 为高。
- `motor_fault_latched==0`。
- `motor_enabled==0`。
- 当前不在 `ALIGN_HOLD`。

条件不满足时立即返回 ACK=1、2 或 4，不改变电机状态。

对齐期间：

- `ENABLE`、`VELOCITY`、再次 `ALIGN` 返回 ACK=4。
- `VELOCITY` 不刷新 200 ms 通信看门狗。
- `ESTOP` 立即中止对齐。若存在待完成的 ALIGN 请求，先以原 ALIGN 的 SEQ 发送 ACK=6，再以 ESTOP 自己的 SEQ 发送 ACK=0；随后执行普通停车。
- `GET_STATUS` 正常返回，`mode=4` 表示对齐中。
- FLT 外部中断仍可抢占并执行 `motorFaultTrip()`；主循环检测到故障锁存后，以 ACK=6 结束待处理的 ALIGN 请求。

## 代码边界

- `foc.h`：增加 `MODE_ALIGN`、对齐时间常量和公开的状态机接口。
- `foc.c`：只保留电机侧的安全退出或控制状态支持，不在这里解析 UART。
- `main.c`：保存对齐请求 SEQ 和状态；从协议分发启动状态机；在 1 kHz 段推进、读取编码器、完成并发送 ACK。
- `serial_protocol.h`：增加 `SERIAL_CMD_ALIGN=0x07`。
- `serial_protocol.c`：无需改变帧格式和解析算法。
- 协议文档：更新主协议和 ALIGN 扩展，明确 `mode=4`、RESULT=6、延迟 ACK 与当前上电有效范围。

## 验收

1. EN=0 时发送 ALIGN：电机短暂对齐后停止，约 1 秒后收到 ACK=0，STATUS 显示 `en=0`。
2. EN=1 时发送 ALIGN：立即收到 ACK=4，电机状态不变。
3. 对齐期间发送 VELOCITY：收到 ACK=4，速度看门狗不被刷新。
4. 对齐期间发送 ESTOP：立即关闭 EN；先收到原 ALIGN 请求的 ACK=6，再收到 ESTOP 自己的 ACK=0。
5. 将 FLT 拉低：PWM 和 EN 立即关闭，对齐请求以失败结束。
6. 重启 STM32：`zero_electric_angle` 不保留，必须再次 ALIGN。
