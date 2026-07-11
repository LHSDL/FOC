#ifndef __FOC_H__
#define __FOC_H__

#include "main.h"
#include <math.h>

/* ========== 电机参数 ========== */
#define MOTOR_POLE_PAIRS        7
#define VOLTAGE_POWER_SUPPLY    12.0f
#define PWM_PERIOD              3600.0f

/* ========== 速度控制参数 ========== */
#define CONTROL_FREQ            4000.0f   /* TIM2 中断频率 (Hz) */
#define SPEED_LOW               10.0f     /* 低于此速度无扭矩 */
#define SPEED_HIGH              200.0f    /* 达到此速度满扭矩 */
#define UQ_MIN_DIVIDER          16.0f     /* Uq_max = Vbus / 1.8 */
#define UQ_MAX_DIVIDER          1.8f      /* Uq_min = Vbus / 16 */
#define SPEED_ACCEL             80.0f     /* 加减速速率 */

/* ========== 位置控制参数 (PID) ========== */
#define PID_KP                  0.06f     /* 比例增益 */
#define PID_KI                  0.0001f      /* 积分增益 */
#define PID_KD                  0.0f      /* 微分增益 */
#define PID_DEAD_ZONE           0.8f      /* 到位死区 (°) */
#define PID_INTEGRAL_MAX        5000.0f     /* 积分限幅 */
#define PID_OUTPUT_MAX          3.0f     /* Uq 输出限幅 (V) */
#define ALIGN_VOLTAGE           2.0f      /* Ud voltage used by align command */
#define ALIGN_HOLD_MS            1000U
#define ALIGN_TIMEOUT_MS         1500U
#define CONTROL_TASK_FREQ        1000U    /* Sensor and closed-loop task rate (Hz) */
#define CONTROL_TASK_DIVIDER     4U       /* CONTROL_FREQ / CONTROL_TASK_FREQ */
#define VELOCITY_SAMPLE_TICKS    10U      /* 10 ms velocity measurement window */
#define VELOCITY_FILTER_ALPHA    0.25f    /* First-order low-pass coefficient */
#define VELOCITY_KP              0.003f   /* V per (deg/s) */
#define VELOCITY_KI              0.010f   /* V per degree */
#define VELOCITY_INTEGRAL_MAX    200.0f   /* deg*s */
#define VELOCITY_OUTPUT_MAX      2.0f     /* Initial velocity-loop Uq limit (V) */
#define VELOCITY_TARGET_MAX      1000.0f  /* deg/s */
#define VELOCITY_ACCEL           1000.0f  /* deg/s^2 */
#define VELOCITY_STOP_DEADBAND   5.0f     /* deg/s */
#define SOFT_LIMIT_ENABLED        1U
#define SOFT_LIMIT_MIN_DEG        35.0f
#define SOFT_LIMIT_MAX_DEG        325.0f
#define SOFT_LIMIT_MARGIN_DEG     5.0f
#define POSITION_RAMP_SPEED     240.0f    /* position target speed (deg/s) */

/* ========== 控制模式 ========== */
#define MODE_SPEED              0
#define MODE_POSITION           1
#define MODE_TORQUE             2
#define MODE_VELOCITY           3
#define MODE_ALIGN              4

/* ========== 全局状态 ========== */
extern float  shaft_angle;              /* 机械角度 (rad) */
extern float  current_speed;            /* 当前实际速度 */
extern float  target_speed;             /* 目标速度（main 里设置）*/
extern uint8_t motor_enabled;           /* 使能标志 */
extern uint8_t control_mode;            /* 当前模式 */
extern float  target_position;          /* 目标机械角度 (°) */
extern float  current_position;         /* AS5600 读取的当前角度 (°) */
extern float  phase_offset;             /* 相位校准偏移 (rad) */
extern float  debug_torque;             /* fixed Uq for torque debug */
extern float  measured_velocity;        /* Measured mechanical velocity (deg/s) */
extern float  target_velocity;          /* Final mechanical velocity target (deg/s) */
extern float  current_velocity_target;  /* Ramped mechanical velocity target (deg/s) */
extern float  velocity_uq;              /* Velocity-loop Uq output (V) */
extern float  zero_electric_angle;      /* electrical zero from align */
extern volatile uint8_t motor_fault_latched;

/* ========== FOC 核心 ========== */
void  setPhaseVoltage(float Uq, float Ud, float angle_el);
void  setPwm(float Ua, float Ub, float Uc);
void  motorFaultTrip(void);
float normalizeAngle(float angle);

/* ========== 速度开环 ========== */
float velocityOpenloop(float velocity);
float computeUqBySpeed(float velocity);
void  updateSpeedRamp(float target);
void  updateVelocityRamp(float target);
void  velocityControl(float target_velocity_deg_s);
void  resetVelocityController(void);

/* ========== 位置闭环 ========== */
void  positionControl(float target_angle_deg);
float positionRamp(float current_target_deg, float final_target_deg, float dt_s);
void  motorUpdateSensor(uint16_t raw_angle);
float constrainPositionTarget(float target_deg);
float constrainVelocityTarget(float requested_velocity);
int8_t softLimitState(void);

/* ========== 工具 ========== */
#define _constrain(amt, low, high) \
    ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

#endif
