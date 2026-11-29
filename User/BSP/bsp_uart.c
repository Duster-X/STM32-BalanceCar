/**
 * @file    bsp_uart.c
 * @brief   USART2 串口中断收发与环形缓冲区驱动实现
 */
#include "bsp_uart.h"

#include "component_ringbuf.h"
#include "main.h"

#include <stddef.h>

extern UART_HandleTypeDef huart2;

#define BSP_UART_RX_BUF_SIZE 128U
#define BSP_UART_TX_BUF_SIZE 256U

static uint8_t s_rx_storage[BSP_UART_RX_BUF_SIZE];
static uint8_t s_tx_storage[BSP_UART_TX_BUF_SIZE];

static RingBuf_t s_rx_rb;
static RingBuf_t s_tx_rb;

static uint8_t s_rx_isr_byte = 0U;
static uint8_t s_tx_isr_byte = 0U;
static volatile uint8_t s_tx_busy = 0U;

static void BSP_UartStartRx(void)
{
    (void)HAL_UART_Receive_IT(&huart2, &s_rx_isr_byte, 1U);
}

/* 启动发送：关中断保护发送忙标志与环形缓冲区出队 */
static void BSP_UartKickTx(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (s_tx_busy == 0U)
    {
        if (RingBuf_Pop(&s_tx_rb, &s_tx_isr_byte))
        {
            s_tx_busy = 1U;
            if (HAL_UART_Transmit_IT(&huart2, &s_tx_isr_byte, 1U) != HAL_OK)
            {
                s_tx_busy = 0U;
            }
        }
    }

    if (primask == 0U)
    {
        __enable_irq();
    }
}

/* 初始化串口收发环形缓冲区并开启单字节中断接收 */
void BSP_UartInit(void)
{
    /* USART2 硬件外设与 NVIC 中断由 CubeMX 生成的 MX_USART2_UART_Init() 初始化 */
    RingBuf_Init(&s_rx_rb, s_rx_storage, BSP_UART_RX_BUF_SIZE);
    RingBuf_Init(&s_tx_rb, s_tx_storage, BSP_UART_TX_BUF_SIZE);
    s_tx_busy = 0U;
    BSP_UartStartRx();
}

/* 将待发送数据关中断压入发送环形缓冲区，并触发异步发送 */
uint16_t BSP_UartWrite(const uint8_t *data, uint16_t len)
{
    uint16_t queued = 0U;
    uint32_t primask;

    if ((data == NULL) || (len == 0U))
    {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    for (uint16_t i = 0U; i < len; ++i)
    {
        if (!RingBuf_Push(&s_tx_rb, data[i]))
        {
            break;
        }
        ++queued;
    }
    if (primask == 0U)
    {
        __enable_irq();
    }

    if (queued > 0U)
    {
        BSP_UartKickTx();
    }

    return queued;
}

bool BSP_UartReadByte(uint8_t *out_byte)
{
    return RingBuf_Pop(&s_rx_rb, out_byte);
}

/* USART2 接收完成中断回调：将收到的数据存入接收环形缓冲区并立即重启单字节接收 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        (void)RingBuf_Push(&s_rx_rb, s_rx_isr_byte);
        BSP_UartStartRx();
    }
}

/* USART2 发送完成中断回调：从发送环形缓冲区取出下一字节继续发送，队列为空时清除忙标志 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        if (RingBuf_Pop(&s_tx_rb, &s_tx_isr_byte))
        {
            if (HAL_UART_Transmit_IT(&huart2, &s_tx_isr_byte, 1U) != HAL_OK)
            {
                s_tx_busy = 0U;
            }
        }
        else
        {
            s_tx_busy = 0U;
        }
    }
}

/* USART2 通信错误中断回调：清除溢出/噪声/帧错误标志并重启接收中断，防止异常后接收停止 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        BSP_UartStartRx();
    }
}
