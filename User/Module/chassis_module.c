/**
 * @file    chassis_module.c
 * @brief   底盘电机输出与编码器反馈模块实现
 */
#include "chassis_module.h"

#include "encoder_device.h"
#include "motor_device.h"

#include <stddef.h>

static int16_t s_pwm_left = 0;
static int16_t s_pwm_right = 0;

void ChassisModule_Init(void)
{
    s_pwm_left = 0;
    s_pwm_right = 0;
    MotorDevice_Stop();
    EncoderDevice_ResetTotal();
}

void ChassisModule_SetDirectPwm(int16_t left_pwm, int16_t right_pwm)
{
    s_pwm_left = left_pwm;
    s_pwm_right = right_pwm;
    MotorDevice_SetSpeed(s_pwm_left, s_pwm_right);
}

void ChassisModule_Stop(void)
{
    ChassisModule_SetDirectPwm(0, 0);
}

void ChassisModule_StopAndZero(void)
{
    ChassisModule_Stop();
    EncoderDevice_ResetTotal();
}

void ChassisModule_GetStatus(ChassisStatus_t *out_status)
{
    if (out_status == NULL)
    {
        return;
    }

    out_status->pwm_left = s_pwm_left;
    out_status->pwm_right = s_pwm_right;
    out_status->enc_delta_left = EncoderDevice_GetDelta5ms(ENCODER_LEFT);
    out_status->enc_delta_right = EncoderDevice_GetDelta5ms(ENCODER_RIGHT);
}
