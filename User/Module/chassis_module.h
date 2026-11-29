/**
 * @file    chassis_module.h
 * @brief   底盘电机输出与编码器反馈模块接口声明
 */
#ifndef CHASSIS_MODULE_H
#define CHASSIS_MODULE_H

#include <stdint.h>

/* 底盘状态快照结构体 */
typedef struct
{
    int16_t pwm_left;       /* 左轮当前 PWM */
    int16_t pwm_right;      /* 右轮当前 PWM */
    int16_t enc_delta_left; /* 左轮 5ms 编码器增量 */
    int16_t enc_delta_right;/* 右轮 5ms 编码器增量 */
} ChassisStatus_t;

/* 初始化底盘模块（停止电机并清零编码器） */
void ChassisModule_Init(void);

/* 直接设置左右轮有符号 PWM */
void ChassisModule_SetDirectPwm(int16_t left_pwm, int16_t right_pwm);

/* 停止双轮电机（PWM 置 0） */
void ChassisModule_Stop(void);

/* 停止双轮电机并清零编码器累计值 */
void ChassisModule_StopAndZero(void);

/* 获取当前电机 PWM 与编码器状态快照 */
void ChassisModule_GetStatus(ChassisStatus_t *out_status);

#endif /* CHASSIS_MODULE_H */
