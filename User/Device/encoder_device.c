/**
 * @file    encoder_device.c
 * @brief   车轮编码器设备驱动实现（极性校正与速度/里程物理量换算）
 */
#include "encoder_device.h"

#include "bsp_encoder.h"

void EncoderDevice_Init(void)
{
    BSP_EncoderResetTotal();
}

int16_t EncoderDevice_GetDelta5ms(EncoderId_t id)
{
    int16_t val;

    /* 读取硬件 5ms 增量并根据极性宏统一方向（正值 = 前进） */
    if (id == ENCODER_LEFT)
    {
        val = BSP_EncoderGetDelta5ms(BSP_ENCODER_LEFT);
#if (ENCODER_LEFT_DIR_INV != 0)
        val = (int16_t)(-val);
#endif
        return val;
    }
    else if (id == ENCODER_RIGHT)
    {
        val = BSP_EncoderGetDelta5ms(BSP_ENCODER_RIGHT);
#if (ENCODER_RIGHT_DIR_INV != 0)
        val = (int16_t)(-val);
#endif
        return val;
    }

    return 0;
}

int32_t EncoderDevice_GetTotal(EncoderId_t id)
{
    int32_t val;

    /* 读取累计脉冲并根据极性宏统一方向 */
    if (id == ENCODER_LEFT)
    {
        val = BSP_EncoderGetTotal(BSP_ENCODER_LEFT);
#if (ENCODER_LEFT_DIR_INV != 0)
        val = -val;
#endif
        return val;
    }
    else if (id == ENCODER_RIGHT)
    {
        val = BSP_EncoderGetTotal(BSP_ENCODER_RIGHT);
#if (ENCODER_RIGHT_DIR_INV != 0)
        val = -val;
#endif
        return val;
    }

    return 0;
}

void EncoderDevice_ResetTotal(void)
{
    BSP_EncoderResetTotal();
}
