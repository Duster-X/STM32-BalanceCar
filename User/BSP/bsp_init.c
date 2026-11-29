/**
 * @file    bsp_init.c
 * @brief   板级支持包统一初始化实现
 */
#include "bsp_init.h"

#include "bsp_encoder.h"
#include "bsp_i2c.h"
#include "bsp_key.h"
#include "bsp_motor.h"
#include "bsp_uart.h"

/* 依次初始化各板级外设模块，调用前需确保 CubeMX 已完成系统时钟与外设初始化 */
void BSP_Init(void)
{
    BSP_KeyInit();
    BSP_I2C_Init();
    BSP_MotorInit();
    BSP_EncoderInit();
    BSP_UartInit();
}
