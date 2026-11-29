/**
 * @file    bsp_encoder.h
 * @brief   编码器板级驱动接口声明（基于 TIM3/TIM4 编码器模式与 TIM1 5ms 定时采样）
 */
#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdint.h>

/* 编码器通道标识 */
typedef enum
{
    BSP_ENCODER_LEFT = 0,
    BSP_ENCODER_RIGHT,
    BSP_ENCODER_COUNT
} BSP_EncoderId_t;

/* 启动 TIM3/TIM4 编码器接口及 TIM1 5ms 采样中断（需先完成 CubeMX 外设初始化） */
void BSP_EncoderInit(void);

/* 获取最近 5ms 窗口内的有符号编码器脉冲增量（单位：脉冲数） */
int16_t BSP_EncoderGetDelta5ms(BSP_EncoderId_t id);

/* 获取自初始化或复位以来的累计有符号脉冲数（单位：脉冲数） */
int32_t BSP_EncoderGetTotal(BSP_EncoderId_t id);

/* 将左右轮累计编码器脉冲数清零 */
void BSP_EncoderResetTotal(void);

/* 获取 TIM1 5ms 采样节拍计数（200Hz 递增） */
uint32_t BSP_EncoderGetSampleTick(void);

#endif
