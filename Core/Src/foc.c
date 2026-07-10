#include "foc.h"
#include "tim.h"

float debug_torque = 0.0f;
float measured_velocity = 0.0f;
float target_velocity = 0.0f;
float current_velocity_target = 0.0f;
float velocity_uq = 0.0f;
float zero_electric_angle = 0.0f;
volatile uint8_t motor_fault_latched = 0;

/* ========== 全局状态定义 ========== */
float  shaft_angle      = 0.0f;   /* 机械角度 (rad)，不断累加 */
float  current_speed    = 0.0f;   /* 当前速度（经过斜坡平滑）*/
float  target_speed     = 0.0f;   /* 默认目标速度，main 里可以改 */
uint8_t motor_enabled   = 0;      /* 1=使能, 0=关断 */
uint8_t control_mode    = MODE_SPEED;  /* 默认速度模式 */
float  target_position  = 0.0f;   /* 目标机械角度 (°) */
float  current_position = 0.0f;   /* AS5600 最新角度 (°) */
float  phase_offset     = 0.0f;   /* 相位校准偏移 (rad) */

/* PID 状态（静态，仅 foc.c 内部使用）*/
static float pid_integral   = 0.0f;
static float pid_last_error = 0.0f;
static float velocity_integral = 0.0f;

/* ========== 256 点 sin 查表 (值域 [-1.0, +1.0]) ========== */
static const float sin_table[256] = {
     0.0000,  0.0245,  0.0491,  0.0736,  0.0980,  0.1224,  0.1467,  0.1710,
     0.1951,  0.2191,  0.2430,  0.2667,  0.2903,  0.3137,  0.3369,  0.3599,
     0.3827,  0.4052,  0.4276,  0.4496,  0.4714,  0.4929,  0.5141,  0.5350,
     0.5556,  0.5758,  0.5957,  0.6152,  0.6344,  0.6532,  0.6716,  0.6895,
     0.7071,  0.7242,  0.7410,  0.7572,  0.7730,  0.7883,  0.8032,  0.8176,
     0.8315,  0.8449,  0.8577,  0.8701,  0.8819,  0.8932,  0.9040,  0.9142,
     0.9239,  0.9330,  0.9415,  0.9495,  0.9569,  0.9638,  0.9700,  0.9757,
     0.9808,  0.9853,  0.9892,  0.9925,  0.9952,  0.9973,  0.9988,  0.9997,
     1.0000,  0.9997,  0.9988,  0.9973,  0.9952,  0.9925,  0.9892,  0.9853,
     0.9808,  0.9757,  0.9700,  0.9638,  0.9569,  0.9495,  0.9415,  0.9330,
     0.9239,  0.9142,  0.9040,  0.8932,  0.8819,  0.8701,  0.8577,  0.8449,
     0.8315,  0.8176,  0.8032,  0.7883,  0.7730,  0.7572,  0.7410,  0.7242,
     0.7071,  0.6895,  0.6716,  0.6532,  0.6344,  0.6152,  0.5957,  0.5758,
     0.5556,  0.5350,  0.5141,  0.4929,  0.4714,  0.4496,  0.4276,  0.4052,
     0.3827,  0.3599,  0.3369,  0.3137,  0.2903,  0.2667,  0.2430,  0.2191,
     0.1951,  0.1710,  0.1467,  0.1224,  0.0980,  0.0736,  0.0491,  0.0245,
     0.0000, -0.0245, -0.0491, -0.0736, -0.0980, -0.1224, -0.1467, -0.1710,
    -0.1951, -0.2191, -0.2430, -0.2667, -0.2903, -0.3137, -0.3369, -0.3599,
    -0.3827, -0.4052, -0.4276, -0.4496, -0.4714, -0.4929, -0.5141, -0.5350,
    -0.5556, -0.5758, -0.5957, -0.6152, -0.6344, -0.6532, -0.6716, -0.6895,
    -0.7071, -0.7242, -0.7410, -0.7572, -0.7730, -0.7883, -0.8032, -0.8176,
    -0.8315, -0.8449, -0.8577, -0.8701, -0.8819, -0.8932, -0.9040, -0.9142,
    -0.9239, -0.9330, -0.9415, -0.9495, -0.9569, -0.9638, -0.9700, -0.9757,
    -0.9808, -0.9853, -0.9892, -0.9925, -0.9952, -0.9973, -0.9988, -0.9997,
    -1.0000, -0.9997, -0.9988, -0.9973, -0.9952, -0.9925, -0.9892, -0.9853,
    -0.9808, -0.9757, -0.9700, -0.9638, -0.9569, -0.9495, -0.9415, -0.9330,
    -0.9239, -0.9142, -0.9040, -0.8932, -0.8819, -0.8701, -0.8577, -0.8449,
    -0.8315, -0.8176, -0.8032, -0.7883, -0.7730, -0.7572, -0.7410, -0.7242,
    -0.7071, -0.6895, -0.6716, -0.6532, -0.6344, -0.6152, -0.5957, -0.5758,
    -0.5556, -0.5350, -0.5141, -0.4929, -0.4714, -0.4496, -0.4276, -0.4052,
    -0.3827, -0.3599, -0.3369, -0.3137, -0.2903, -0.2667, -0.2430, -0.2191,
    -0.1951, -0.1710, -0.1467, -0.1224, -0.0980, -0.0736, -0.0491, -0.0245
};

/* 常量: 256 / (2*PI) — 角度→索引的换算 */
#define ANGLE_TO_IDX  40.743665f   /* 256.0f / (2.0f * PI) */

/* ================================================================
 * setPhaseVoltage — FOC 核心：Uq/Ud + 电角度 → 三相 PWM
 *   用查表替代 sinf/cosf，ISR 耗时从 ~50µs 降到 ~5µs
 * ================================================================ */
void setPhaseVoltage(float Uq, float Ud, float angle_el)
{
    /* 1. 角度→表索引（一次乘法 + 位与，无需归一化）*/
    uint16_t idx = (uint16_t)(angle_el * ANGLE_TO_IDX);
    float sin_val = sin_table[idx & 0xFF];
    float cos_val = sin_table[(idx + 64) & 0xFF];  /* cos(θ) = sin(θ+90°) */

    /* 2. 逆 Park：旋转 d-q → 静止 α-β */
    float Ualpha = Ud * cos_val - Uq * sin_val;
    float Ubeta  = Ud * sin_val + Uq * cos_val;

    /* 3. 逆 Clarke + 中心对齐：α-β → 三相 ABC */
    float Ua = Ualpha + VOLTAGE_POWER_SUPPLY / 2.0f;
    float Ub = (1.732f * Ubeta - Ualpha) / 2.0f + VOLTAGE_POWER_SUPPLY / 2.0f;
    float Uc = -(Ualpha + 1.732f * Ubeta) / 2.0f + VOLTAGE_POWER_SUPPLY / 2.0f;

    /* 4. 写入 PWM */
    setPwm(Ua, Ub, Uc);
}

/* ================================================================
 * setPwm — 三相电压 → TIM1 CCR
 * ================================================================ */
void setPwm(float Ua, float Ub, float Uc)
{
    int32_t ccr_a = (int32_t)(Ua / VOLTAGE_POWER_SUPPLY * PWM_PERIOD);
    int32_t ccr_b = (int32_t)(Ub / VOLTAGE_POWER_SUPPLY * PWM_PERIOD);
    int32_t ccr_c = (int32_t)(Uc / VOLTAGE_POWER_SUPPLY * PWM_PERIOD);

    ccr_a = _constrain(ccr_a, 0, (int32_t)PWM_PERIOD - 1);
    ccr_b = _constrain(ccr_b, 0, (int32_t)PWM_PERIOD - 1);
    ccr_c = _constrain(ccr_c, 0, (int32_t)PWM_PERIOD - 1);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint16_t)ccr_a);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint16_t)ccr_b);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint16_t)ccr_c);
}

void motorFaultTrip(void)
{
    motor_fault_latched = 1;
    motor_enabled = 0;
    target_speed = 0.0f;
    current_speed = 0.0f;
    debug_torque = 0.0f;
    target_velocity = 0.0f;
    current_velocity_target = 0.0f;
    velocity_integral = 0.0f;
    velocity_uq = 0.0f;

    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
}

/* ================================================================
 * normalizeAngle — 归一化到 [0, 2π)
 * ================================================================ */
float normalizeAngle(float angle)
{
    float a = fmodf(angle, 2.0f * 3.14159265f);
    return (a >= 0.0f) ? a : (a + 2.0f * 3.14159265f);
}

void motorUpdateSensor(uint16_t raw_angle)
{
    static uint8_t initialized = 0;
    static uint8_t sample_ticks = 0;
    static uint16_t window_start_raw = 0;

    current_position = (float)raw_angle * 360.0f / 4096.0f;

    if (!initialized)
    {
        initialized = 1;
        window_start_raw = raw_angle;
        sample_ticks = 0;
        measured_velocity = 0.0f;
        return;
    }

    if (++sample_ticks < VELOCITY_SAMPLE_TICKS)
        return;

    int32_t delta_raw = (int32_t)raw_angle - (int32_t)window_start_raw;
    if (delta_raw > 2048)
        delta_raw -= 4096;
    else if (delta_raw < -2048)
        delta_raw += 4096;

    float instant_velocity = (float)delta_raw * 360.0f *
                             (float)CONTROL_TASK_FREQ /
                             (4096.0f * (float)VELOCITY_SAMPLE_TICKS);

    measured_velocity += VELOCITY_FILTER_ALPHA *
                         (instant_velocity - measured_velocity);

    window_start_raw = raw_angle;
    sample_ticks = 0;
}

/* ================================================================
 * computeUqBySpeed — 根据速度计算 Uq 扭矩电压
 *
 *   曲线:  0 ~ SPEED_LOW        → Uq = Uq_min (微小扭矩)
 *          SPEED_LOW ~ HIGH     → Uq 线性增长
 *          SPEED_HIGH 以上      → Uq = Uq_max (满扭矩)
 *   |speed| 越大，Uq 越大，力越大
 * ================================================================ */
float computeUqBySpeed(float velocity)
{
    float abs_speed = fabsf(velocity);
    float t;

    if (abs_speed < 0.01f)
        return 0.0f;

    if (abs_speed <= SPEED_LOW)
        t = 0.0f;
    else if (abs_speed >= SPEED_HIGH)
        t = 1.0f;
    else
        t = (abs_speed - SPEED_LOW) / (SPEED_HIGH - SPEED_LOW);

    float Uq_min = VOLTAGE_POWER_SUPPLY / UQ_MIN_DIVIDER;
    float Uq_max = VOLTAGE_POWER_SUPPLY / UQ_MAX_DIVIDER;

    return Uq_min + t * (Uq_max - Uq_min);
}

/* ================================================================
 * velocityOpenloop — 开环速度控制，每次定时中断调一次
 *
 *   1. 检查使能
 *   2. 用固定时间步长累加角度
 *   3. 算 Uq
 *   4. 电角度 = 机械角 × 极对数
 *   5. 输出三相电压
 *
 *   调用频率: CONTROL_FREQ (4kHz)
 *   返回: 当前 Uq
 * ================================================================ */
float velocityOpenloop(float velocity)
{
    static uint8_t was_stopped = 1;

    if (!motor_enabled)
    {
        was_stopped = 1;
        setPhaseVoltage(0.0f, 0.0f, 0.0f);
        return 0.0f;
    }

    /* 位置模式不干涉，让主循环的 positionControl 独占 PWM */
    if (control_mode == MODE_POSITION || control_mode == MODE_TORQUE ||
        control_mode == MODE_VELOCITY)
        return 0.0f;

    /* 从 stop/零速 重新启动时，用 AS5600 实际角度同步 shaft_angle */
    if (fabsf(velocity) < 0.01f)
    {
        was_stopped = 1;
        setPhaseVoltage(0.0f, 0.0f, 0.0f);
        return 0.0f;
    }

    if (was_stopped)
    {
        shaft_angle  = current_position * (3.14159265f / 180.0f);
        was_stopped  = 0;
    }

    /* 固定时间步长 = 1 / 控制频率 */
    float Ts = 1.0f / CONTROL_FREQ;

    /* 角度累加：shaft_angle += ω × Δt */
    shaft_angle = normalizeAngle(shaft_angle + velocity * Ts);

    /* 机械角 → 电角度 */
    float angle_el = shaft_angle * MOTOR_POLE_PAIRS;

    /* 速度 → Uq */
    float Uq = computeUqBySpeed(velocity);

    /* 输出三相电压 */
    setPhaseVoltage(Uq, 0.0f, angle_el);

    return Uq;
}

/* ================================================================
 * updateSpeedRamp — 平滑加减速，防止速度突变
 *
 *   在主循环里调用（每 1ms 调一次即可）
 *   让 current_speed 以 SPEED_ACCEL 速率逼近 target_speed
 * ================================================================ */
void updateSpeedRamp(float target)
{
    /* 1ms 周期（在 main 的 while(1) 里每 1ms 调一次）*/
    float dt = 0.001f;

    if (current_speed < target)
    {
        current_speed += SPEED_ACCEL * dt;
        if (current_speed > target) current_speed = target;
    }
    else if (current_speed > target)
    {
        current_speed -= SPEED_ACCEL * dt;
        if (current_speed < target) current_speed = target;
    }
}

/* ================================================================
 * positionControl — 角度闭环 PID，每次 TIM2 中断调一次
 *
 *   1. AS5600 角度由主循环读取存入 current_position
 *   2. 这里只做 PID 运算 + 磁场输出
 *   3. 误差在 ±PID_DEAD_ZONE 内 → 零电流锁定
 *   4. 电角度 = -当前角度 × 极对数（固定转子方向）
 * ================================================================ */
float constrainPositionTarget(float target_deg)
{
    if (!SOFT_LIMIT_ENABLED)
        return target_deg;

    return _constrain(target_deg, SOFT_LIMIT_MIN_DEG, SOFT_LIMIT_MAX_DEG);
}

int8_t softLimitState(void)
{
    if (!SOFT_LIMIT_ENABLED)
        return 0;
    if (current_position <= SOFT_LIMIT_MIN_DEG)
        return -1;
    if (current_position >= SOFT_LIMIT_MAX_DEG)
        return 1;
    return 0;
}

float constrainVelocityTarget(float requested_velocity)
{
    if (!SOFT_LIMIT_ENABLED || requested_velocity == 0.0f)
        return requested_velocity;

    float available_distance;
    if (requested_velocity > 0.0f)
        available_distance = SOFT_LIMIT_MAX_DEG - current_position - SOFT_LIMIT_MARGIN_DEG;
    else
        available_distance = current_position - SOFT_LIMIT_MIN_DEG - SOFT_LIMIT_MARGIN_DEG;

    if (available_distance <= 0.0f)
        return 0.0f;

    float safe_speed = sqrtf(2.0f * VELOCITY_ACCEL * available_distance);
    if (fabsf(requested_velocity) > safe_speed)
        return (requested_velocity > 0.0f) ? safe_speed : -safe_speed;

    return requested_velocity;
}

float positionRamp(float current_target_deg, float final_target_deg, float dt_s)
{
    if (SOFT_LIMIT_ENABLED)
    {
        current_target_deg = constrainPositionTarget(current_target_deg);
        final_target_deg = constrainPositionTarget(final_target_deg);

        float error = final_target_deg - current_target_deg;
        float max_step = POSITION_RAMP_SPEED * dt_s;
        if (error > max_step)
            current_target_deg += max_step;
        else if (error < -max_step)
            current_target_deg -= max_step;
        else
            current_target_deg = final_target_deg;

        return constrainPositionTarget(current_target_deg);
    }

    current_target_deg = fmodf(current_target_deg, 360.0f);
    final_target_deg = fmodf(final_target_deg, 360.0f);
    if (current_target_deg < 0.0f) current_target_deg += 360.0f;
    if (final_target_deg < 0.0f) final_target_deg += 360.0f;

    float error = final_target_deg - current_target_deg;
    if (error > 180.0f)  error -= 360.0f;
    if (error < -180.0f) error += 360.0f;

    float max_step = POSITION_RAMP_SPEED * dt_s;
    if (max_step < 0.0f) max_step = 0.0f;

    if (error > max_step)
        current_target_deg += max_step;
    else if (error < -max_step)
        current_target_deg -= max_step;
    else
        current_target_deg = final_target_deg;

    current_target_deg = fmodf(current_target_deg, 360.0f);
    return (current_target_deg >= 0.0f) ? current_target_deg : (current_target_deg + 360.0f);
}

void resetVelocityController(void)
{
    velocity_integral = 0.0f;
    velocity_uq = 0.0f;
}

void updateVelocityRamp(float target)
{
    float max_step = VELOCITY_ACCEL * 0.001f;

    if (current_velocity_target < target)
    {
        current_velocity_target += max_step;
        if (current_velocity_target > target)
            current_velocity_target = target;
    }
    else if (current_velocity_target > target)
    {
        current_velocity_target -= max_step;
        if (current_velocity_target < target)
            current_velocity_target = target;
    }
}

void velocityControl(float target_velocity_deg_s)
{
    if (!motor_enabled)
    {
        resetVelocityController();
        setPhaseVoltage(0.0f, 0.0f, 0.0f);
        return;
    }

    if (fabsf(target_velocity_deg_s) < VELOCITY_STOP_DEADBAND &&
        fabsf(measured_velocity) < VELOCITY_STOP_DEADBAND)
    {
        resetVelocityController();
        setPhaseVoltage(0.0f, 0.0f, 0.0f);
        return;
    }

    float error = target_velocity_deg_s - measured_velocity;
    float proportional = VELOCITY_KP * error;
    float candidate_integral = velocity_integral + error * 0.001f;
    candidate_integral = _constrain(candidate_integral,
                                    -VELOCITY_INTEGRAL_MAX,
                                    VELOCITY_INTEGRAL_MAX);

    float candidate_uq = proportional + VELOCITY_KI * candidate_integral;
    if (!((candidate_uq > VELOCITY_OUTPUT_MAX && error > 0.0f) ||
          (candidate_uq < -VELOCITY_OUTPUT_MAX && error < 0.0f)))
    {
        velocity_integral = candidate_integral;
    }

    velocity_uq = proportional + VELOCITY_KI * velocity_integral;
    velocity_uq = _constrain(velocity_uq, -VELOCITY_OUTPUT_MAX,
                              VELOCITY_OUTPUT_MAX);

    float mech_rad = current_position * (3.14159265f / 180.0f);
    float angle_el = normalizeAngle(-mech_rad * (float)MOTOR_POLE_PAIRS -
                                    zero_electric_angle);
    setPhaseVoltage(-velocity_uq, 0.0f, angle_el);
}

void positionControl(float target_angle_deg)
{
    if (!motor_enabled)
    {
        pid_integral = 0.0f;
        pid_last_error = 0.0f;
        setPhaseVoltage(0.0f, 0.0f, 0.0f);
        return;
    }

    /* 1. 角度误差，归一化到 [-180, 180] */
    float target = constrainPositionTarget(target_angle_deg);
    float error = target - current_position;
    if (!SOFT_LIMIT_ENABLED)
    {
        if (error > 180.0f)  error -= 360.0f;
        if (error < -180.0f) error += 360.0f;
    }

    /* 2. 死区：到位后零电流锁定 */
    if (fabsf(error) < PID_DEAD_ZONE)
    {
        pid_integral = 0.0f;
        pid_last_error = 0.0f;
        setPhaseVoltage(0.0f, 0.0f, 0.0f);
        return;
    }

    /* 3. PID 运算 */
    pid_integral += error;
    pid_integral = _constrain(pid_integral, -PID_INTEGRAL_MAX, PID_INTEGRAL_MAX);

    float derivative = error - pid_last_error;
    pid_last_error = error;

    float Uq = PID_KP * error + PID_KI * pid_integral + PID_KD * derivative;
    Uq = _constrain(Uq, -PID_OUTPUT_MAX, PID_OUTPUT_MAX);

    /* 4. 复用速度模式的心脏 setPhaseVoltage */
    float mech_rad = current_position * (3.14159265f / 180.0f);
    float angle_el = normalizeAngle(-mech_rad * (float)MOTOR_POLE_PAIRS - zero_electric_angle);

    setPhaseVoltage(-Uq, 0.0f, angle_el);
}
