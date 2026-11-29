/**
 * @file    motor_device.c
 * @brief   直流减速电机设备驱动实现（左右轮极性适配与限幅输出）
 */
#include "motor_device.h"

/* 将 PWM 输出限幅在 [-MOTOR_MAX_PWM, +MOTOR_MAX_PWM] 范围内 */
static int16_t MotorDevice_Clamp(int16_t pwm)
{
    if (pwm > MOTOR_MAX_PWM)
    {
        return MOTOR_MAX_PWM;
    }
    if (pwm < -MOTOR_MAX_PWM)
    {
        return -MOTOR_MAX_PWM;
    }
    return pwm;
}

void MotorDevice_Init(void)
{
    BSP_MotorStopAll();
}

void MotorDevice_SetSpeed(int16_t left_pwm, int16_t right_pwm)
{
    int16_t l = MotorDevice_Clamp(left_pwm);
    int16_t r = MotorDevice_Clamp(right_pwm);

    /* 根据极性宏对电机输出取反，确保正值对应小车前进 */
#if (MOTOR_LEFT_DIR_INV != 0)
    l = (int16_t)(-l);
#endif

#if (MOTOR_RIGHT_DIR_INV != 0)
    r = (int16_t)(-r);
#endif

    BSP_MotorSetPwm(BSP_MOTOR_LEFT, l);
    BSP_MotorSetPwm(BSP_MOTOR_RIGHT, r);
}

void MotorDevice_Stop(void)
{
    BSP_MotorStopAll();
}
