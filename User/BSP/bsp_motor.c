/**
 * @file    bsp_motor.c
 * @brief   TB6612 电机驱动板级实现（TIM2 PWM 调速与 GPIO 方向控制）
 */
#include "bsp_motor.h"

#include "main.h"

extern TIM_HandleTypeDef htim2;

/* TB6612 电机驱动硬件资源映射 */
typedef struct
{
    GPIO_TypeDef *in1_port;
    uint16_t in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t in2_pin;
    uint32_t tim_channel;
} BSP_MotorHw_t;

static const BSP_MotorHw_t s_motor_hw[BSP_MOTOR_COUNT] =
{
    {LIN1_GPIO_Port, LIN1_Pin, LIN2_GPIO_Port, LIN2_Pin, TIM_CHANNEL_1},
    {RIN1_GPIO_Port, RIN1_Pin, RIN2_GPIO_Port, RIN2_Pin, TIM_CHANNEL_2},
};

/* 初始化电机驱动并默认停机，随后使能 PWM 通道 */
void BSP_MotorInit(void)
{
    /* 依赖 CubeMX 完成 TIM2 PWM 及 LIN1/LIN2/RIN1/RIN2 方向引脚初始化 */
    BSP_MotorStopAll();
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
}

/* 根据有符号 PWM 值控制电机正反转、滑行停机及占空比输出 */
void BSP_MotorSetPwm(BSP_MotorId_t id, int16_t pwm)
{
    uint32_t abs_pwm;
    const BSP_MotorHw_t *hw;

    if (id >= BSP_MOTOR_COUNT)
    {
        return;
    }

    hw = &s_motor_hw[id];

    if (pwm > BSP_MOTOR_PWM_MAX)
    {
        pwm = BSP_MOTOR_PWM_MAX;
    }
    else if (pwm < -BSP_MOTOR_PWM_MAX)
    {
        pwm = -BSP_MOTOR_PWM_MAX;
    }

    if (pwm > 0)
    {
        HAL_GPIO_WritePin(hw->in1_port, hw->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(hw->in2_port, hw->in2_pin, GPIO_PIN_RESET);
        abs_pwm = (uint32_t)pwm;
    }
    else if (pwm < 0)
    {
        HAL_GPIO_WritePin(hw->in1_port, hw->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(hw->in2_port, hw->in2_pin, GPIO_PIN_SET);
        abs_pwm = (uint32_t)(-pwm);
    }
    else
    {
        HAL_GPIO_WritePin(hw->in1_port, hw->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(hw->in2_port, hw->in2_pin, GPIO_PIN_RESET);
        abs_pwm = 0U;
    }

    __HAL_TIM_SET_COMPARE(&htim2, hw->tim_channel, abs_pwm);
}

void BSP_MotorStopAll(void)
{
    for (uint8_t i = 0U; i < (uint8_t)BSP_MOTOR_COUNT; ++i)
    {
        BSP_MotorSetPwm((BSP_MotorId_t)i, 0);
    }
}
