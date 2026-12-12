/**
  ******************************************************************************
  * @file    app_chassis.c
  * @brief   底盘运动控制: 差速运动学 + PID + 速度规划(梯形加减速)
  *
  * 控制架构:
  *   目标(v,w) -> 速度规划(梯形) -> 差速运动学 -> 左右轮目标rpm
  *        -> 每轮PID(目标-实际) -> 下发给伺服驱动器
  ******************************************************************************
  */
#include "app_chassis.h"
#include "app_canopen.h"
#include "main.h"
#include <math.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* ======================== PID 控制器 ======================== */
typedef struct {
    float kp, ki, kd;
    float integral;
    float prev_error;
    float integral_limit;   /* 积分限幅 */
    float output_limit;     /* 输出限幅 (rpm) */
} pid_t;

static float PID_Update(pid_t *p, float error, float dt)
{
    float derivative;

    p->integral += error * dt;
    /* 积分限幅 (抗积分饱和) */
    if (p->integral > p->integral_limit)  p->integral = p->integral_limit;
    if (p->integral < -p->integral_limit) p->integral = -p->integral_limit;

    derivative = (error - p->prev_error) / dt;
    p->prev_error = error;

    float out = p->kp * error + p->ki * p->integral + p->kd * derivative;

    if (out >  p->output_limit) out =  p->output_limit;
    if (out < -p->output_limit) out = -p->output_limit;
    return out;
}

static void PID_Reset(pid_t *p)
{
    p->integral = 0.0f;
    p->prev_error = 0.0f;
}

/* ======================== 底盘状态 ======================== */
typedef struct {
    float target_linear;     /* m/s */
    float target_angular;    /* rad/s */

    float profiled_linear;   /* 规划后线速度 (经过梯形加减速) */
    float profiled_angular;  /* 规划后角速度 */

    float actual_linear;     /* 实测线速度 */
    float actual_angular;    /* 实测角速度 */

    int32_t target_left_rpm;
    int32_t target_right_rpm;
    int32_t actual_left_rpm;
    int32_t actual_right_rpm;
} chassis_t;

static chassis_t chassis;
static pid_t     pid_left;
static pid_t     pid_right;

/* PID 默认参数 (需根据实车调试) */
static const pid_t PID_DEFAULT = {
    .kp = 1.0f, .ki = 0.5f, .kd = 0.0f,
    .integral_limit = 500.0f,
    .output_limit   = 1000.0f,
};

/* ======================== 工具函数 ======================== */
static inline float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* 线速度 m/s -> 电机 rpm */
static inline float mps_to_rpm(float mps)
{
    /* rpm = mps * 60 / (2*pi*R) * gear_ratio */
    return mps * 60.0f / (2.0f * M_PI * CHASSIS_WHEEL_RADIUS_M) * CHASSIS_GEAR_RATIO;
}

/* 电机 rpm -> 线速度 m/s */
static inline float rpm_to_mps(float rpm)
{
    return rpm * (2.0f * M_PI * CHASSIS_WHEEL_RADIUS_M) / 60.0f / CHASSIS_GEAR_RATIO;
}

/* ======================== 初始化 ======================== */
void App_Chassis_Init(void)
{
    chassis.target_linear     = 0.0f;
    chassis.target_angular    = 0.0f;
    chassis.profiled_linear   = 0.0f;
    chassis.profiled_angular  = 0.0f;
    chassis.actual_linear     = 0.0f;
    chassis.actual_angular    = 0.0f;
    chassis.target_left_rpm   = 0;
    chassis.target_right_rpm  = 0;
    chassis.actual_left_rpm   = 0;
    chassis.actual_right_rpm  = 0;

    pid_left  = PID_DEFAULT;
    pid_right = PID_DEFAULT;
    PID_Reset(&pid_left);
    PID_Reset(&pid_right);
}

/* ======================== 速度规划 (梯形加减速) ======================== */
/* 在 dt 时间内, 将 cur 朝 target 推进, 最大变化率为 max_rate */
static float ramp(float cur, float target, float max_rate, float dt)
{
    float diff = target - cur;
    float max_step = max_rate * dt;
    if (diff >  max_step) return cur + max_step;
    if (diff < -max_step) return cur - max_step;
    return target;
}

/* ======================== 设置目标 ======================== */
void App_Chassis_SetTarget(float linear_mps, float angular_rps)
{
    chassis.target_linear  = clampf(linear_mps,  -CHASSIS_MAX_LINEAR_MPS,  CHASSIS_MAX_LINEAR_MPS);
    chassis.target_angular = clampf(angular_rps, -CHASSIS_MAX_ANGULAR_RPS, CHASSIS_MAX_ANGULAR_RPS);
}

void App_Chassis_EmergencyStop(void)
{
    chassis.target_linear  = 0.0f;
    chassis.target_angular = 0.0f;
    chassis.profiled_linear  = 0.0f;
    chassis.profiled_angular = 0.0f;
    PID_Reset(&pid_left);
    PID_Reset(&pid_right);
    /* 立即下发零速 */
#if CANOPEN_SINGLE_NODE_TEST != 2
    App_Servo_SetVelocity(CANOPEN_NODE_LEFT,  0);
#endif
#if CANOPEN_SINGLE_NODE_TEST != 1
    App_Servo_SetVelocity(CANOPEN_NODE_RIGHT, 0);
#endif
#if DAYAN_DRIVER_ENABLED
    extern void App_Dayan_BrakeLock(void);
    App_Dayan_BrakeLock();   /* 急停锁死抱闸 (安全); 不禁用电机, 后续 set 自动松闸恢复 */
#endif
}

void App_Chassis_GetStatus(float *target_linear, float *target_angular,
                           float *actual_linear, float *actual_angular)
{
    if (target_linear)  *target_linear  = chassis.target_linear;
    if (target_angular) *target_angular = chassis.target_angular;
    if (actual_linear)  *actual_linear  = chassis.actual_linear;
    if (actual_angular) *actual_angular = chassis.actual_angular;
}

/* ======================== 主控制循环 ======================== */
void App_Chassis_ControlLoop(void)
{
    float dt = CHASSIS_CTRL_PERIOD_MS / 1000.0f;

    /* 1. 速度规划: 对目标速度做梯形加减速, 避免冲击 */
    chassis.profiled_linear = ramp(chassis.profiled_linear,
                                   chassis.target_linear,
                                   CHASSIS_MAX_ACCEL_MPS2, dt);
    chassis.profiled_angular = ramp(chassis.profiled_angular,
                                    chassis.target_angular,
                                    CHASSIS_MAX_ALPHA_RPS2, dt);

    /* 1.5 过零死区保护:
     *   (a) 方向翻转边沿: 规划速度从非死区进入死区时, 清一次 PID 积分
     *       (事件驱动, 非每周期清零, 避免丢失保持记忆)
     *   (b) 零速锁定: target 与 profiled 都在死区内且稳定 N 周期后钳位为 0,
     *       直到 target 离开死区才解锁 (滞回, 防止边界反复锁定-解锁振荡)
     */
    {
        static int8_t prev_dir_lin = 0;   /* 上周期方向: +1 / -1 / 0 */
        static int8_t prev_dir_ang = 0;
        static uint8_t stable_lin = 0;
        static uint8_t stable_ang = 0;
        static uint8_t locked_lin = 0;    /* 零速锁定标志 */
        static uint8_t locked_ang = 0;

        const float dz_lin = CHASSIS_ZERO_DEADZONE_MPS;
        const float dz_ang = CHASSIS_ZERO_DEADZONE_RPS;
        const uint8_t stable_n = CHASSIS_DEADZONE_STABLE_CNT;

        /* ---- 线速度通道 ---- */
        int8_t cur_lin = (chassis.profiled_linear >  dz_lin) ? 1 :
                         (chassis.profiled_linear < -dz_lin) ? -1 : 0;
        if (cur_lin == 0 && prev_dir_lin != 0) {
            PID_Reset(&pid_left);
            PID_Reset(&pid_right);
        }
        prev_dir_lin = cur_lin;

        if (locked_lin) {
            if (fabsf(chassis.target_linear) > dz_lin) {
                locked_lin = 0;  /* target 离开死区 -> 解锁 */
                stable_lin = 0;
            } else {
                chassis.profiled_linear = 0.0f;  /* 保持零速 */
            }
        } else if (fabsf(chassis.profiled_linear) < dz_lin &&
                   fabsf(chassis.target_linear)   < dz_lin) {
            if (stable_lin < stable_n) stable_lin++;
            if (stable_lin >= stable_n) {
                chassis.profiled_linear = 0.0f;
                locked_lin = 1;
                PID_Reset(&pid_left);
                PID_Reset(&pid_right);
            }
        } else {
            stable_lin = 0;
        }

        /* ---- 角速度通道 (同理) ---- */
        int8_t cur_ang = (chassis.profiled_angular >  dz_ang) ? 1 :
                         (chassis.profiled_angular < -dz_ang) ? -1 : 0;
        if (cur_ang == 0 && prev_dir_ang != 0) {
            PID_Reset(&pid_left);
            PID_Reset(&pid_right);
        }
        prev_dir_ang = cur_ang;

        if (locked_ang) {
            if (fabsf(chassis.target_angular) > dz_ang) {
                locked_ang = 0;
                stable_ang = 0;
            } else {
                chassis.profiled_angular = 0.0f;
            }
        } else if (fabsf(chassis.profiled_angular) < dz_ang &&
                   fabsf(chassis.target_angular)   < dz_ang) {
            if (stable_ang < stable_n) stable_ang++;
            if (stable_ang >= stable_n) {
                chassis.profiled_angular = 0.0f;
                locked_ang = 1;
                PID_Reset(&pid_left);
                PID_Reset(&pid_right);
            }
        } else {
            stable_ang = 0;
        }
    }

    /* 2. 差速运动学: (v, w) -> 左右轮线速度 -> rpm */
    float v  = chassis.profiled_linear;
    float w  = chassis.profiled_angular;
    float half_base = CHASSIS_WHEEL_BASE_M / 2.0f;

    float left_mps  = v - w * half_base;
    float right_mps = v + w * half_base;

    int32_t left_target_rpm  = (int32_t)mps_to_rpm(left_mps);
    int32_t right_target_rpm = (int32_t)mps_to_rpm(right_mps);

    chassis.target_left_rpm  = left_target_rpm;
    chassis.target_right_rpm = right_target_rpm;

    /* 3. 读取左右轮实际速度 */
    int32_t act_left = 0, act_right = 0;
#if CANOPEN_SINGLE_NODE_TEST != 2
    int ret_left = App_Servo_GetActualVelocity(CANOPEN_NODE_LEFT, &act_left);
#else
    int ret_left = 0;
#endif
#if CANOPEN_SINGLE_NODE_TEST != 1
    int ret_right = App_Servo_GetActualVelocity(CANOPEN_NODE_RIGHT, &act_right);
#else
    int ret_right = 0;
#endif
    chassis.actual_left_rpm  = act_left;
    chassis.actual_right_rpm = act_right;

    /* 4. 每轮 PID 修正: 目标 rpm - 实际 rpm -> 修正量, 叠加到目标下发 */
    float err_left  = (float)left_target_rpm  - (float)act_left;
    float err_right = (float)right_target_rpm - (float)act_right;

    float corr_left  = PID_Update(&pid_left,  err_left,  dt);
    float corr_right = PID_Update(&pid_right, err_right, dt);

    int32_t cmd_left  = (int32_t)(left_target_rpm  + corr_left);
    int32_t cmd_right = (int32_t)(right_target_rpm + corr_right);

#if DAYAN_DRIVER_ENABLED
    extern int App_Dayan_BypassPID(void);   /* 大研驱动: 1=旁路外环 PID (cmd 直给 target) */
    /* 大研: 旁路底盘外环 PID, cmd 直接 = target_rpm, 与厂家上位机开环行为一致.
     * chassis 的外环 PID (kp=1/ki=0.5) 是为 Kinco 调校的, 套在大研自带的内部速度环外会
     * 冲突振荡 (实测 tgt=286 时 cmd 饱和 -714, act 在 1500~3300 乱摆). 默认旁路即稳定.
     * 此块仅大研构建编译, Kinco 构建完全移除, 不影响其原有 PID 行为. */
    if (App_Dayan_BypassPID()) {
        cmd_left  = left_target_rpm;
        cmd_right = right_target_rpm;
        PID_Reset(&pid_left);    /* 旁路时清积分, 防止重新投入时积分饱和冲击 */
        PID_Reset(&pid_right);
    }
    /* 目标=0 (死区锁定后) 时强制下发 0, 保证停止指令一定生效 (旁路/非旁路都生效). */
    if (left_target_rpm  == 0) { cmd_left  = 0; PID_Reset(&pid_left);  }
    if (right_target_rpm == 0) { cmd_right = 0; PID_Reset(&pid_right); }
    /* 抱闸未就绪 (释放中/锁死且有运动指令) 时强制零速, 防止带抱闸运动磨损/过流.
     * 非阻塞: 用 HAL_GetTick 计时 DAYAN_BRAKE_RELEASE_DELAY_MS, 就绪后自动放行. */
    extern int App_Dayan_BrakeNotReady(int32_t, int32_t);
    if (App_Dayan_BrakeNotReady(cmd_left, cmd_right)) {
        cmd_left = 0; cmd_right = 0;
        PID_Reset(&pid_left); PID_Reset(&pid_right);
    }
#endif

    /* 5. 下发给伺服驱动器 */
#if CANOPEN_SINGLE_NODE_TEST != 2
    App_Servo_SetVelocity(CANOPEN_NODE_LEFT,  cmd_left);
#else
    (void)cmd_left;
#endif
#if CANOPEN_SINGLE_NODE_TEST != 1
    App_Servo_SetVelocity(CANOPEN_NODE_RIGHT, cmd_right);
#else
    (void)cmd_right;
#endif

    /* 6. 计算机体实际速度 */
    float act_left_mps  = rpm_to_mps((float)act_left);
    float act_right_mps = rpm_to_mps((float)act_right);
    chassis.actual_linear  = (act_left_mps + act_right_mps) / 2.0f;
    chassis.actual_angular = (act_right_mps - act_left_mps) / CHASSIS_WHEEL_BASE_M;

    /* 7. 诊断: 每秒打印一次目标/实际速度 + 状态字 */
    static uint32_t last_print_ms = 0;
    uint32_t now = HAL_GetTick();
    if (now - last_print_ms >= 1000) {
        last_print_ms = now;
        uint16_t sw_l = 0, sw_r = 0;
#if CANOPEN_SINGLE_NODE_TEST != 2
        App_Servo_GetStatusword(CANOPEN_NODE_LEFT, &sw_l);
#endif
#if CANOPEN_SINGLE_NODE_TEST != 1
        App_Servo_GetStatusword(CANOPEN_NODE_RIGHT, &sw_r);
#endif
        printf("[CHASSIS] L: tgt=%ld act=%ld(ret=%d) sw=0x%04X | R: tgt=%ld act=%ld(ret=%d) sw=0x%04X\r\n",
               (long)left_target_rpm, (long)act_left, ret_left, sw_l,
               (long)right_target_rpm, (long)act_right, ret_right, sw_r);
    }
}
