/**
 * @file    bsp_init.h
 * @brief   板级支持包统一初始化接口声明
 */
#ifndef BSP_INIT_H
#define BSP_INIT_H

/* 统一初始化所有板级支持包外设（需在 CubeMX 外设初始化完成后调用） */
void BSP_Init(void);

#endif
