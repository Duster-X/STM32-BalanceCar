/**
 * @file    key_module.h
 * @brief   按键扫描、消抖与事件队列管理模块接口声明
 */
#ifndef KEY_MODULE_H
#define KEY_MODULE_H

#include "bsp_key.h"

#include <stdbool.h>
#include <stdint.h>

/* 按键编号枚举 */
typedef enum
{
    KEY_ID_1 = 0,
    KEY_ID_2,
    KEY_ID_3,
    KEY_ID_4,
    KEY_ID_COUNT
} KeyId_t;

/* 按键事件类型枚举 */
typedef enum
{
    KEY_EVENT_NONE = 0,     /* 无事件 */
    KEY_EVENT_PRESS,        /* 按下 */
    KEY_EVENT_SHORT_CLICK,  /* 短按触发 */
    KEY_EVENT_LONG_PRESS,   /* 长按触发 */
    KEY_EVENT_RELEASE       /* 释放 */
} KeyEventType_t;

/* 按键事件队列元素 */
typedef struct
{
    KeyId_t id;             /* 按键编号 */
    KeyEventType_t type;    /* 事件类型 */
} KeyEvent_t;

/* 初始化按键模块及各按键消抖器 */
void KeyModule_Init(void);

/* 周期非阻塞按键扫描与消抖处理 */
void KeyModule_Process(void);

/* 查询指定按键当前是否处于稳定按下状态 */
bool KeyModule_IsPressed(KeyId_t id);

/* 获取指定按键累计消抖按下次数 */
uint32_t KeyModule_GetPressCount(KeyId_t id);

/* 清零所有按键的按下计数 */
void KeyModule_ResetCounts(void);

/* 从 FIFO 队列弹出一个按键事件（队列空返回 false） */
bool KeyModule_PopEvent(KeyEvent_t *out_event);

#endif
