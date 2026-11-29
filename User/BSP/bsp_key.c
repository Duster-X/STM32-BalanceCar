/**
 * @file    bsp_key.c
 * @brief   板载按键 GPIO 扫描驱动实现
 */
#include "bsp_key.h"

#include "main.h"

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} BSP_KeyPin_t;

/* 按键硬件引脚映射：KEY1->PB1, KEY2->PB0, KEY3->PA5, KEY4->PA4（上拉输入，低电平有效） */
static const BSP_KeyPin_t s_key_pins[BSP_KEY_COUNT] =
{
    {GPIOB, GPIO_PIN_1},
    {GPIOB, GPIO_PIN_0},
    {GPIOA, GPIO_PIN_5},
    {GPIOA, GPIO_PIN_4},
};

void BSP_KeyInit(void)
{
    /* GPIO 时钟与上拉输入模式已由 CubeMX 生成的 MX_GPIO_Init() 初始化 */
}

uint8_t BSP_KeyReadRaw(BSP_KeyId_t id)
{
    GPIO_PinState state;

    if (id >= BSP_KEY_COUNT)
    {
        return 0U;
    }

    state = HAL_GPIO_ReadPin(s_key_pins[id].port, s_key_pins[id].pin);
    return (state == GPIO_PIN_RESET) ? 1U : 0U;
}
