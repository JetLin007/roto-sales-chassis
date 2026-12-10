#ifndef __APP_CHASSIS_H__
#define __APP_CHASSIS_H__

#include <stdint.h>

/* ======================== 底盘机械参数 (根据实车修改) ======================== */
#ifndef CHASSIS_WHEEL_RADIUS_M
#define CHASSIS_WHEEL_RADIUS_M    0.10f    /* 轮子半径 (m)  100mm */
#endif
#ifndef CHASSIS_WHEEL_BASE_M
#define CHASSIS_WHEEL_BASE_M      1.01f    /* 左右轮中心距 (m)  1010mm */
#endif
#ifndef CHASSIS_GEAR_RATIO
#define CHASSIS_GEAR_RATIO        30.0f    /* 电机到轮子的减速比 */
#endif

/* 最大速度/加速度限制 */
#ifndef CHASSIS_MAX_LINEAR_MPS
#define CHASSIS_MAX_LINEAR_MPS    1.0f     /* 最大线速度 m/s */
#endif
#ifndef CHASSIS_MAX_ANGULAR_RPS
#define CHASSIS_MAX_ANGULAR_RPS   2.0f     /* 最大角速度 rad/s */
#endif
#ifndef CHASSIS_MAX_ACCEL_MPS2
#define CHASSIS_MAX_ACCEL_MPS2    1.0f     /* 最大线加速度 m/s^2 */
#endif
#ifndef CHASSIS_MAX_ALPHA_RPS2
#define CHASSIS_MAX_ALPHA_RPS2    2.0f     /* 最大角加速度 rad/s^2 */
#endif

/* 控制周期 (ms) */
#define CHASSIS_CTRL_PERIOD_MS    10

/* 过零死区保护: 目标速度低于此值时钳位到 0, 防止 0 附近抖动导致频繁换向 */
#ifndef CHASSIS_ZERO_DEADZONE_MPS
#define CHASSIS_ZERO_DEADZONE_MPS   0.02f   /* 线速度死区 (m/s), 约 5.7 rpm */
#endif
#ifndef CHASSIS_ZERO_DEADZONE_RPS
#define CHASSIS_ZERO_DEADZONE_RPS   0.05f   /* 角速度死区 (rad/s) */
#endif
/* 死区稳定判定周期数 (去抖, 避免边界反复锁定-解锁) */
#define CHASSIS_DEADZONE_STABLE_CNT  3

/* ======================== 初始化与控制 ======================== */
/* 初始化底盘 (PID 参数清零等, 不启动 CANopen) */
void App_Chassis_Init(void);

/* 设置目标线速度 (m/s) 和角速度 (rad/s) */
void App_Chassis_SetTarget(float linear_mps, float angular_rps);

/* 急停 (立即零速) */
void App_Chassis_EmergencyStop(void);

/* 获取当前状态 */
void App_Chassis_GetStatus(float *target_linear, float *target_angular,
                           float *actual_linear, float *actual_angular);

/* ======================== 控制循环 (由任务周期性调用) ======================== */
void App_Chassis_ControlLoop(void);

#endif /* __APP_CHASSIS_H__ */
