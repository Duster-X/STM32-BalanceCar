/**
 * @file    component_debounce.h
 * @brief   通用按键消抖与短按/长按状态机组件接口声明
 */
#ifndef COMPONENT_DEBOUNCE_H
#define COMPONENT_DEBOUNCE_H

#include <stdint.h>

typedef enum
{
    DEBOUNCE_EVENT_NONE = 0,
    DEBOUNCE_EVENT_PRESS,       /* 消抖后的按下边沿 */
    DEBOUNCE_EVENT_SHORT_CLICK, /* 未达长按阈值即释放（短按） */
    DEBOUNCE_EVENT_LONG_PRESS,  /* 持续按下超过长按阈值（每次按下仅触发一次） */
    DEBOUNCE_EVENT_RELEASE      /* 长按后的消抖释放边沿 */
} DebounceEvent_t;

typedef struct
{
    uint16_t debounce_ms;    /* 消抖稳定时间阈值（ms） */
    uint16_t long_press_ms;  /* 长按判定时间阈值（ms） */
    uint32_t last_change_ms; /* 最近一次原始电平变化的时间戳 */
    uint32_t press_start_ms; /* 稳定按下的起始时间戳 */
    uint8_t last_raw;        /* 上一次采样到的原始电平状态 */
    uint8_t stable_state;    /* 消抖后的稳定状态（1: 按下, 0: 释放） */
    uint8_t long_fired;      /* 本次按下是否已触发过长按事件 */
} Debounce_t;

/* 初始化按键消抖实例 */
void Debounce_Init(Debounce_t *deb,
                   uint16_t debounce_ms,
                   uint16_t long_press_ms,
                   uint32_t now_ms);

/* 周期性输入当前原始按键状态与时间戳，返回消抖事件 */
DebounceEvent_t Debounce_Update(Debounce_t *deb,
                                uint8_t raw_pressed,
                                uint32_t now_ms);

/* 查询当前消抖后的稳定按压状态（1: 按下, 0: 释放） */
uint8_t Debounce_IsPressed(const Debounce_t *deb);

#endif
