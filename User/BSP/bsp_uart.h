/**
 * @file    bsp_uart.h
 * @brief   USART2 串口中断收发与环形缓冲区接口声明
 */
#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stdint.h>

/* 初始化 USART2 中断接收与非阻塞发送环形缓冲区（依赖 CubeMX 完成 USART2 初始化） */
void BSP_UartInit(void);

/* 非阻塞方式将数据写入发送环形缓冲区：返回实际成功入队的字节数 */
uint16_t BSP_UartWrite(const uint8_t *data, uint16_t len);

/* 从接收环形缓冲区读取 1 字节：读取成功返回 true，缓冲区为空返回 false */
bool BSP_UartReadByte(uint8_t *out_byte);

#endif
