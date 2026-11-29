/**
 * @file    component_debounce.c
 * @brief   通用按键消抖与短按/长按事件状态机实现
 */
#include "component_debounce.h"

#include <stddef.h>

void Debounce_Init(Debounce_t *deb,
                   uint16_t debounce_ms,
                   uint16_t long_press_ms,
                   uint32_t now_ms)
{
    if (deb == NULL)
    {
        return;
    }

    deb->debounce_ms = debounce_ms;
    deb->long_press_ms = long_press_ms;
    deb->last_change_ms = now_ms;
    deb->press_start_ms = now_ms;
    deb->last_raw = 0U;
    deb->stable_state = 0U;
    deb->long_fired = 0U;
}

DebounceEvent_t Debounce_Update(Debounce_t *deb,
                                uint8_t raw_pressed,
                                uint32_t now_ms)
{
    uint8_t raw;

    if (deb == NULL)
    {
        return DEBOUNCE_EVENT_NONE;
    }

    /* 原始电平发生变化时重置消抖计时起点 */
    raw = (raw_pressed != 0U) ? 1U : 0U;
    if (raw != deb->last_raw)
    {
        deb->last_raw = raw;
        deb->last_change_ms = now_ms;
    }

    /* 原始状态维持超过消抖时间，更新稳定状态并触发边沿事件 */
    if ((raw != deb->stable_state) &&
        ((uint32_t)(now_ms - deb->last_change_ms) >= (uint32_t)deb->debounce_ms))
    {
        deb->stable_state = raw;
        if (deb->stable_state != 0U)
        {
            deb->press_start_ms = now_ms;
            deb->long_fired = 0U;
            return DEBOUNCE_EVENT_PRESS;
        }
        else
        {
            if (deb->long_fired != 0U)
            {
                return DEBOUNCE_EVENT_RELEASE;
            }
            return DEBOUNCE_EVENT_SHORT_CLICK;
        }
    }

    /* 稳定按下期间达到长按阈值，触发一次长按事件 */
    if ((deb->stable_state != 0U) &&
        (deb->long_fired == 0U) &&
        (deb->long_press_ms > 0U) &&
        ((uint32_t)(now_ms - deb->press_start_ms) >= (uint32_t)deb->long_press_ms))
    {
        deb->long_fired = 1U;
        return DEBOUNCE_EVENT_LONG_PRESS;
    }

    return DEBOUNCE_EVENT_NONE;
}

uint8_t Debounce_IsPressed(const Debounce_t *deb)
{
    if (deb == NULL)
    {
        return 0U;
    }
    return deb->stable_state;
}
