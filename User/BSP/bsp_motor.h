/**
 * @file    bsp_motor.h
 * @brief   TB6612 电机驱动板级接口声明（PWM 输出与方向引脚控制）
 */
#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include <stdint.h>

/* PWM 占空比最大值（对应 TIM2 ARR 满量程） */
#define BSP_MOTOR_PWM_MAX 3600

/* 电机通道枚举 */
typedef enum
{
    BSP_MOTOR_LEFT = 0,
    BSP_MOTOR_RIGHT,
    BSP_MOTOR_COUNT
} BSP_MotorId_t;

/* 初始化 TB6612 电机 PWM 输出与方向控制引脚（依赖 CubeMX 完成 TIM2 与 GPIO 初始化） */
void BSP_MotorInit(void);

/* 设置电机有符号 PWM 占空比：范围 [-BSP_MOTOR_PWM_MAX, +BSP_MOTOR_PWM_MAX]，0 为滑行停机 */
void BSP_MotorSetPwm(BSP_MotorId_t id, int16_t pwm);

/* 立即停止所有电机（滑行模式：IN1=0, IN2=0, PWM=0） */
void BSP_MotorStopAll(void);

#endif
