/**
 * @file    key_module.c
 * @brief   板载按键周期消抖与事件 FIFO 队列模块实现
 */
#include "key_module.h"

#include "bsp_time.h"
#include "component_debounce.h"

#include <stddef.h>

#define KEY_DEBOUNCE_MS      20U
#define KEY_LONG_PRESS_MS    800U
#define KEY_EVENT_QUEUE_SIZE 8U

static Debounce_t s_debouncers[KEY_ID_COUNT];
static uint32_t s_press_counts[KEY_ID_COUNT];

static KeyEvent_t s_event_queue[KEY_EVENT_QUEUE_SIZE];
static uint8_t s_queue_head = 0U;
static uint8_t s_queue_tail = 0U;
static uint8_t s_queue_count = 0U;

/* 将消抖后的按键事件写入环形 FIFO 队列 */
static void KeyModule_PushEvent(KeyId_t id, KeyEventType_t type)
{
    if (s_queue_count >= KEY_EVENT_QUEUE_SIZE)
    {
        return;
    }

    s_event_queue[s_queue_head].id = id;
    s_event_queue[s_queue_head].type = type;
    s_queue_head = (uint8_t)((s_queue_head + 1U) % KEY_EVENT_QUEUE_SIZE);
    ++s_queue_count;
}

static KeyEventType_t KeyModule_MapDebounceEvent(DebounceEvent_t ev)
{
    switch (ev)
    {
        case DEBOUNCE_EVENT_PRESS:
            return KEY_EVENT_PRESS;

        case DEBOUNCE_EVENT_SHORT_CLICK:
            return KEY_EVENT_SHORT_CLICK;

        case DEBOUNCE_EVENT_LONG_PRESS:
            return KEY_EVENT_LONG_PRESS;

        case DEBOUNCE_EVENT_RELEASE:
            return KEY_EVENT_RELEASE;

        default:
            return KEY_EVENT_NONE;
    }
}

/* 初始化按键消抖器实例并清空事件队列 */
void KeyModule_Init(void)
{
    uint32_t now_ms = BSP_TimeGetMs();

    s_queue_head = 0U;
    s_queue_tail = 0U;
    s_queue_count = 0U;

    for (uint8_t i = 0U; i < (uint8_t)KEY_ID_COUNT; ++i)
    {
        Debounce_Init(&s_debouncers[i], KEY_DEBOUNCE_MS, KEY_LONG_PRESS_MS, now_ms);
        s_press_counts[i] = 0U;
    }
}

/* 周期扫描所有按键并更新消抖状态机，产生有效事件时入队 */
void KeyModule_Process(void)
{
    uint32_t now_ms = BSP_TimeGetMs();

    for (uint8_t i = 0U; i < (uint8_t)KEY_ID_COUNT; ++i)
    {
        uint8_t raw = BSP_KeyReadRaw((BSP_KeyId_t)i);
        DebounceEvent_t deb_ev = Debounce_Update(&s_debouncers[i], raw, now_ms);

        if (deb_ev != DEBOUNCE_EVENT_NONE)
        {
            KeyEventType_t key_ev = KeyModule_MapDebounceEvent(deb_ev);

            if (key_ev == KEY_EVENT_PRESS)
            {
                ++s_press_counts[i];
            }

            if (key_ev != KEY_EVENT_NONE)
            {
                KeyModule_PushEvent((KeyId_t)i, key_ev);
            }
        }
    }
}

bool KeyModule_IsPressed(KeyId_t id)
{
    if (id >= KEY_ID_COUNT)
    {
        return false;
    }
    return (Debounce_IsPressed(&s_debouncers[id]) != 0U);
}

uint32_t KeyModule_GetPressCount(KeyId_t id)
{
    if (id >= KEY_ID_COUNT)
    {
        return 0U;
    }
    return s_press_counts[id];
}

void KeyModule_ResetCounts(void)
{
    for (uint8_t i = 0U; i < (uint8_t)KEY_ID_COUNT; ++i)
    {
        s_press_counts[i] = 0U;
    }
}

bool KeyModule_PopEvent(KeyEvent_t *out_event)
{
    if ((out_event == NULL) || (s_queue_count == 0U))
    {
        return false;
    }

    *out_event = s_event_queue[s_queue_tail];
    s_queue_tail = (uint8_t)((s_queue_tail + 1U) % KEY_EVENT_QUEUE_SIZE);
    --s_queue_count;
    return true;
}
