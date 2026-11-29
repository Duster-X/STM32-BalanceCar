/**
 * @file    bsp_encoder.c
 * @brief   编码器板级驱动实现（TIM3/TIM4 正交编码器采集与 TIM1 5ms 定时采样）
 */
#include "bsp_encoder.h"

#include "main.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

static volatile int16_t s_delta_5ms[BSP_ENCODER_COUNT];
static volatile int32_t s_total_counts[BSP_ENCODER_COUNT];
static volatile uint32_t s_sample_tick = 0U;

static uint16_t s_prev_raw[BSP_ENCODER_COUNT];

/* 启动编码器接口及 TIM1 5ms 定时中断 */
void BSP_EncoderInit(void)
{
    for (uint8_t i = 0U; i < (uint8_t)BSP_ENCODER_COUNT; ++i)
    {
        s_delta_5ms[i] = 0;
        s_total_counts[i] = 0;
        s_prev_raw[i] = 0U;
    }
    s_sample_tick = 0U;

    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    __HAL_TIM_SET_COUNTER(&htim4, 0U);

    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

    /* TIM1 已在 CubeMX 中配置为 5ms (200Hz) 更新中断，TIM3/TIM4 配置为编码器模式 */
    HAL_TIM_Base_Start_IT(&htim1);
}

int16_t BSP_EncoderGetDelta5ms(BSP_EncoderId_t id)
{
    if (id >= BSP_ENCODER_COUNT)
    {
        return 0;
    }
    return s_delta_5ms[id];
}

/* 关中断原子读取自启动或清零以来的累计脉冲数 */
int32_t BSP_EncoderGetTotal(BSP_EncoderId_t id)
{
    int32_t val;
    uint32_t primask;

    if (id >= BSP_ENCODER_COUNT)
    {
        return 0;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    val = s_total_counts[id];
    if (primask == 0U)
    {
        __enable_irq();
    }

    return val;
}

void BSP_EncoderResetTotal(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_total_counts[BSP_ENCODER_LEFT] = 0;
    s_total_counts[BSP_ENCODER_RIGHT] = 0;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

uint32_t BSP_EncoderGetSampleTick(void)
{
    return s_sample_tick;
}

/* TIM1 5ms 定时更新中断回调：通过 16 位无符号差值强转 int16_t 自动处理计数器溢出并累加总脉冲 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        uint16_t curr_l = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
        uint16_t curr_r = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);

        int16_t dl = (int16_t)(curr_l - s_prev_raw[BSP_ENCODER_LEFT]);
        int16_t dr = (int16_t)(curr_r - s_prev_raw[BSP_ENCODER_RIGHT]);

        s_prev_raw[BSP_ENCODER_LEFT] = curr_l;
        s_prev_raw[BSP_ENCODER_RIGHT] = curr_r;

        s_delta_5ms[BSP_ENCODER_LEFT] = dl;
        s_delta_5ms[BSP_ENCODER_RIGHT] = dr;

        s_total_counts[BSP_ENCODER_LEFT] += (int32_t)dl;
        s_total_counts[BSP_ENCODER_RIGHT] += (int32_t)dr;

        ++s_sample_tick;
    }
}
