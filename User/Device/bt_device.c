/**
 * @file    bt_device.c
 * @brief   蓝牙透传串口设备驱动实现
 */
#include "bt_device.h"

#include "bsp_uart.h"

void BtDevice_Init(void)
{
    /* USART2 收发环形缓冲区由 BSP_UartInit() 初始化 */
}

uint16_t BtDevice_Send(const uint8_t *data, uint16_t len)
{
    return BSP_UartWrite(data, len);
}

bool BtDevice_ReadByte(uint8_t *out_byte)
{
    return BSP_UartReadByte(out_byte);
}
