/**
 * @file    bsp_key.h
 * @brief   板载按键 GPIO 读取接口声明
 */
#ifndef BSP_KEY_H
#define BSP_KEY_H

#include <stdint.h>

/* 板载按键通道枚举 */
typedef enum
{
    BSP_KEY_1 = 0,
    BSP_KEY_2,
    BSP_KEY_3,
    BSP_KEY_4,
    BSP_KEY_COUNT
} BSP_KeyId_t;

/* 初始化按键资源（依赖 CubeMX 完成 GPIO 上拉输入初始化） */
void BSP_KeyInit(void);

/* 读取指定按键原始状态：返回 1 表示按下（低电平有效），0 表示释放 */
uint8_t BSP_KeyReadRaw(BSP_KeyId_t id);

#endif
