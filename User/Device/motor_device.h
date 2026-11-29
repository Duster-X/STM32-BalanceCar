/**
 * @file    motor_device.h
 * @brief   直流减速电机设备接口声明（极性适配与限幅驱动）
 */
#ifndef MOTOR_DEVICE_H
#define MOTOR_DEVICE_H

#include "bsp_motor.h"

#include <stdint.h>

/* 电机 PWM 占空比上限 */
#define MOTOR_MAX_PWM        BSP_MOTOR_PWM_MAX

/* 电机方向极性取反：给定正 PWM 若车轮反转则设为 1 */
#define MOTOR_LEFT_DIR_INV   0
#define MOTOR_RIGHT_DIR_INV  1

/* 初始化电机设备层并确保电机处于停止状态 */
void MotorDevice_Init(void);

/* 设置左右轮有符号 PWM（范围 [-MOTOR_MAX_PWM, +MOTOR_MAX_PWM]，正值 = 前进） */
void MotorDevice_SetSpeed(int16_t left_pwm, int16_t right_pwm);

/* 立即停止左右两侧电机 */
void MotorDevice_Stop(void);

#endif
