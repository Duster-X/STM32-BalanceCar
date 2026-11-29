/**
 * @file    bsp_time.c
 * @brief   系统毫秒级时基接口实现
 */
#include "bsp_time.h"

#include "main.h"

/* 基于 CubeMX SysTick/HAL_GetTick() 获取系统毫秒时基 */
uint32_t BSP_TimeGetMs(void)
{
    return HAL_GetTick();
}
