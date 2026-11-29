/**
 * @file    encoder_device.h
 * @brief   车轮编码器设备接口声明（轮速、里程与脉冲计数换算）
 */
#ifndef ENCODER_DEVICE_H
#define ENCODER_DEVICE_H

#include <stdint.h>

/* 编码器方向极性取反：前推车轮若计数值为负则设为 1 */
#define ENCODER_LEFT_DIR_INV   1
#define ENCODER_RIGHT_DIR_INV  0

/* MG310 电机 (1:20.409 减速比) 13 线霍尔 4 倍频：每圈约 1061 脉冲 */
#define ENCODER_COUNTS_PER_REV 1061

typedef enum
{
    ENCODER_LEFT = 0,
    ENCODER_RIGHT,
    ENCODER_COUNT
} EncoderId_t;

/* 初始化编码器设备层并清零累计计数 */
void EncoderDevice_Init(void);

/* 获取最近 5ms 周期内的有符号脉冲增量（正值表示前进） */
int16_t EncoderDevice_GetDelta5ms(EncoderId_t id);

/* 获取自复位以来的累计有符号脉冲数（正值表示前进） */
int32_t EncoderDevice_GetTotal(EncoderId_t id);

/* 将左右轮编码器累计脉冲计数清零 */
void EncoderDevice_ResetTotal(void);

#endif
