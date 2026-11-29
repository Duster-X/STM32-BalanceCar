/**
 * @file    balance_module.c
 * @brief   两轮自平衡控制模块实现（状态机、直立环、速度环、转向环与倾倒保护）
 */
#include "balance_module.h"

#include "chassis_module.h"
#include "comm_module.h"
#include "component_pid.h"
#include "encoder_device.h"
#include "imu_module.h"
#include "motor_device.h"

#include <math.h>

#define BAL_FALL_ANGLE_DEG      45.0f
#define BAL_PICKUP_ANGLE_DEG    10.0f
#define BAL_VEL_LPF_ALPHA       0.30f
#define BAL_VEL_INT_LIMIT       10000.0f
#define BAL_MOTOR_DEADZONE      160.0f
#define BAL_PWM_MAX_F           ((float)MOTOR_MAX_PWM)

/* 将归一化遥控指令 [-1000..1000] 换算为 5ms 编码器目标速度与转向目标 */
#define BAL_REMOTE_SPEED_SCALE  0.025f
#define BAL_REMOTE_TURN_SCALE   0.0075f
#define BAL_SPEED_RAMP_STEP     0.075f
#define BAL_TURN_RAMP_STEP      1.50f
#define BAL_TURN_PWM_LIMIT      1200.0f
#define BAL_YAW_HOLD_KP         18.0f
#define BAL_YAW_ERR_LIMIT_DEG   30.0f

static BalanceState_t s_state = BAL_STATE_IDLE;
static float s_vel_filt = 0.0f;
static float s_vel_integral = 0.0f;
static float s_speed_ramp = 0.0f;
static float s_turn_ramp = 0.0f;
static float s_yaw_err_deg = 0.0f;

static float BalanceModule_RampToward(float current, float target, float step)
{
    if (target > current + step)
    {
        return current + step;
    }
    if (target < current - step)
    {
        return current - step;
    }
    return target;
}

/* 复位速度环积分项与运动遥控平滑目标 */
static void BalanceModule_ResetControl(void)
{
    s_vel_filt = 0.0f;
    s_vel_integral = 0.0f;
    s_speed_ramp = 0.0f;
    s_turn_ramp = 0.0f;
    s_yaw_err_deg = 0.0f;
    ChassisModule_SetDirectPwm(0, 0);
}

void BalanceModule_Init(void)
{
    s_state = BAL_STATE_IDLE;
    BalanceModule_ResetControl();
}

void BalanceModule_Start(void)
{
    ImuData_t imu;

    ImuModule_GetData(&imu);
    if (imu.state != IMU_STATE_RUNNING)
    {
        s_state = BAL_STATE_IDLE;
        BalanceModule_ResetControl();
        return;
    }

    BalanceModule_ResetControl();
    s_state = BAL_STATE_WAIT_UPRIGHT;
}

void BalanceModule_Stop(void)
{
    s_state = BAL_STATE_IDLE;
    BalanceModule_ResetControl();
}

void BalanceModule_Toggle(void)
{
    if ((s_state == BAL_STATE_ACTIVE) || (s_state == BAL_STATE_WAIT_UPRIGHT))
    {
        BalanceModule_Stop();
    }
    else
    {
        BalanceModule_Start();
    }
}

BalanceState_t BalanceModule_GetState(void)
{
    return s_state;
}

/* 5ms 周期执行平衡状态机与串级 PID 控制输出 */
void BalanceModule_Process(void)
{
    ImuData_t imu;
    CommPidParams_t pid;
    CommStatus_t comm;
    CommBalCmd_t bal_cmd;
    float angle_err;

    /* 处理来自蓝牙的平衡启停指令 */
    bal_cmd = CommModule_ConsumeBalanceCmd();
    if (bal_cmd == COMM_BAL_CMD_STOP)
    {
        BalanceModule_Stop();
    }
    else if (bal_cmd == COMM_BAL_CMD_START)
    {
        BalanceModule_Start();
    }

    ImuModule_GetData(&imu);
    CommModule_GetPidParams(&pid);
    CommModule_GetStatus(&comm);

    /* 空闲或倾倒保护状态下不执行闭环输出 */
    if ((s_state == BAL_STATE_IDLE) || (s_state == BAL_STATE_FALLEN))
    {
        return;
    }

    /* IMU 离线或正在标定时立即退出闭环并停机 */
    if (imu.state != IMU_STATE_RUNNING)
    {
        s_state = BAL_STATE_IDLE;
        BalanceModule_ResetControl();
        return;
    }

    angle_err = imu.pitch_deg - pid.mech_zero_deg;

    /* 待直立状态：车身扶正至阈值内后切入闭环控制 */
    if (s_state == BAL_STATE_WAIT_UPRIGHT)
    {
        if (fabsf(angle_err) <= BAL_PICKUP_ANGLE_DEG)
        {
            BalanceModule_ResetControl();
            s_state = BAL_STATE_ACTIVE;
        }
        return;
    }

    /* 运行状态：倾角超限则触发倾倒保护并停机 */
    if (fabsf(angle_err) > BAL_FALL_ANGLE_DEG)
    {
        s_state = BAL_STATE_FALLEN;
        BalanceModule_ResetControl();
        return;
    }

    {
        int16_t enc_l = EncoderDevice_GetDelta5ms(ENCODER_LEFT);
        int16_t enc_r = EncoderDevice_GetDelta5ms(ENCODER_RIGHT);
        float enc_avg = 0.5f * (float)(enc_l + enc_r);
        float target_speed = (float)comm.remote_speed * BAL_REMOTE_SPEED_SCALE;
        float target_turn = (float)comm.remote_turn * BAL_REMOTE_TURN_SCALE;
        float vel_err;
        float bal_pwm;
        float vel_pwm;
        float turn_pwm;
        float base_pwm;
        float pwm_l;
        float pwm_r;

        /* 平滑遥控目标，避免速度/转向阶跃引起剧烈仰俯抖动 */
        s_speed_ramp = BalanceModule_RampToward(s_speed_ramp, target_speed, BAL_SPEED_RAMP_STEP);
        s_turn_ramp = BalanceModule_RampToward(s_turn_ramp, target_turn, BAL_TURN_RAMP_STEP);

        /* 1. 直立环（PD 控制） */
        bal_pwm = (pid.bal_kp * angle_err) + (pid.bal_kd * imu.pitch_rate_dps);

        /* 2. 速度环（低通滤波 + PI 控制） */
        s_vel_filt = (1.0f - BAL_VEL_LPF_ALPHA) * s_vel_filt + BAL_VEL_LPF_ALPHA * enc_avg;
        vel_err = s_vel_filt - s_speed_ramp;
        s_vel_integral = PID_ClampF(s_vel_integral + vel_err, -BAL_VEL_INT_LIMIT, BAL_VEL_INT_LIMIT);
        vel_pwm = (pid.vel_kp * vel_err) + (pid.vel_ki * s_vel_integral);

        /* 3. 转向与航向锁环（PD 控制；Z 轴向上时右转对应 yaw_rate_dps < 0） */
        if (fabsf(s_turn_ramp) > 0.5f)
        {
            s_yaw_err_deg = 0.0f;
            turn_pwm = (pid.turn_kp * s_turn_ramp) + (pid.turn_kd * imu.yaw_rate_dps);
        }
        else
        {
            s_yaw_err_deg = PID_ClampF(s_yaw_err_deg + (imu.yaw_rate_dps * 0.005f),
                                       -BAL_YAW_ERR_LIMIT_DEG,
                                       BAL_YAW_ERR_LIMIT_DEG);
            turn_pwm = (BAL_YAW_HOLD_KP * s_yaw_err_deg) + (pid.turn_kd * imu.yaw_rate_dps);
        }
        turn_pwm = PID_ClampF(turn_pwm, -BAL_TURN_PWM_LIMIT, BAL_TURN_PWM_LIMIT);

        /* 叠加三环输出并执行死区补偿与 PWM 限幅 */
        base_pwm = bal_pwm + vel_pwm;
        pwm_l = PID_ApplyDeadzone(base_pwm + turn_pwm, BAL_MOTOR_DEADZONE, 50.0f);
        pwm_r = PID_ApplyDeadzone(base_pwm - turn_pwm, BAL_MOTOR_DEADZONE, 50.0f);

        pwm_l = PID_ClampF(pwm_l, -BAL_PWM_MAX_F, BAL_PWM_MAX_F);
        pwm_r = PID_ClampF(pwm_r, -BAL_PWM_MAX_F, BAL_PWM_MAX_F);

        ChassisModule_SetDirectPwm((int16_t)pwm_l, (int16_t)pwm_r);
    }
}
