/**
 * @file    bsp_time.h
 * @brief   系统毫秒级时基获取接口声明
 */
#ifndef BSP_TIME_H
#define BSP_TIME_H

#include <stdint.h>

/* 获取系统启动以来的毫秒计数（单位：ms） */
uint32_t BSP_TimeGetMs(void);

#endif
