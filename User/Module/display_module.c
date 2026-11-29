/**
 * @file    display_module.c
 * @brief   OLED 分页异步刷新与按键交互状态机实现
 */
#include "display_module.h"

#include "balance_module.h"
#include "bsp_time.h"
#include "comm_module.h"
#include "imu_module.h"
#include "key_module.h"
#include "oled_device.h"

#include <stdio.h>

#define DISPLAY_REFRESH_INTERVAL_MS 100U
#define DISPLAY_REPROBE_INTERVAL_MS 500U

/* 显示刷新状态机状态 */
typedef enum
{
    DISPLAY_STATE_IDLE = 0,     /* 空闲等待下次刷新周期 */
    DISPLAY_STATE_FLUSH_PAGE,   /* 分页异步刷屏中 */
    DISPLAY_STATE_OFFLINE_WAIT  /* 屏幕离线，等待周期重连 */
} DisplayState_t;

static DisplayState_t s_state = DISPLAY_STATE_IDLE;
static uint32_t s_last_frame_ms = 0U;
static uint32_t s_last_probe_ms = 0U;
static uint8_t s_flush_page = 0U;

static const char *DisplayModule_BalStateName(BalanceState_t st)
{
    switch (st)
    {
        case BAL_STATE_WAIT_UPRIGHT:
            return "WAIT";

        case BAL_STATE_ACTIVE:
            return "RUN ";

        case BAL_STATE_FALLEN:
            return "FALL";

        default:
            return "IDLE";
    }
}

/* 消费按键事件并分发到平衡启停、轴向切换与 IMU 标定 */
static void DisplayModule_HandleKeys(void)
{
    KeyEvent_t ev;

    while (KeyModule_PopEvent(&ev))
    {
        if (ev.type == KEY_EVENT_SHORT_CLICK)
        {
            if (ev.id == KEY_ID_1)
            {
                BalanceModule_Toggle();
            }
            else if (ev.id == KEY_ID_2)
            {
                ImuModule_TogglePitchAxis();
            }
            else if (ev.id == KEY_ID_4)
            {
                BalanceModule_Stop();
            }
        }
        else if ((ev.type == KEY_EVENT_LONG_PRESS) && (ev.id == KEY_ID_4))
        {
            BalanceModule_Stop();
            ImuModule_StartCalibration();
        }
    }
}

static void DisplayModule_RenderCalibScreen(const ImuData_t *imu)
{
    char line[22];

    if (imu->state == IMU_STATE_WAIT_STILL)
    {
        OLED_DrawString6x8(0U, 2U, "   KEEP CAR STILL    ", 0U);
        snprintf(line,
                 sizeof(line),
                 "   CALIB IN: %us      ",
                 (unsigned)imu->calib_wait_sec);
        OLED_DrawString6x8(0U, 4U, line, 0U);
    }
    else
    {
        OLED_DrawString6x8(0U, 2U, "   CALIBRATING...    ", 0U);
        OLED_DrawString6x8(0U, 4U, "    DO NOT MOVE      ", 0U);
    }
}

static void DisplayModule_RenderMainScreen(uint32_t now_ms, const ImuData_t *imu)
{
    char line[22];
    CommStatus_t comm;
    uint32_t sec = now_ms / 1000U;
    const char *st_str = (imu->state == IMU_STATE_RUNNING) ? "OK" : "OFF";
    const char *ax_str = (imu->axis == IMU_AXIS_X_FORWARD) ? "X-FWD" : "Y-FWD";
    const char *bt_str;

    CommModule_GetStatus(&comm);
    bt_str = comm.link_active ? "OK" : "--";

    OLED_DrawString6x8(0U, 0U, "     BALANCE CAR     ", 1U);

    snprintf(line,
             sizeof(line),
             "IMU:%-3s BT:%s %s ",
             st_str,
             bt_str,
             ax_str);
    OLED_DrawString6x8(0U, 2U, line, 0U);

    snprintf(line,
             sizeof(line),
             "PITCH : %+7.2f deg ",
             (double)imu->pitch_deg);
    OLED_DrawString6x8(0U, 3U, line, 0U);

    snprintf(line,
             sizeof(line),
             "GYRO  : %+7.1f d/s ",
             (double)imu->pitch_rate_dps);
    OLED_DrawString6x8(0U, 4U, line, 0U);

    snprintf(line,
             sizeof(line),
             "BAL:%s  UP:%4lus ",
             DisplayModule_BalStateName(BalanceModule_GetState()),
             (unsigned long)sec);
    OLED_DrawString6x8(0U, 5U, line, 0U);

    OLED_DrawString6x8(0U, 7U, "K1:Bal   L-K4:Calib  ", 0U);
}

static void DisplayModule_RenderFrame(uint32_t now_ms)
{
    ImuData_t imu;

    ImuModule_GetData(&imu);
    OLED_ClearBuffer();

    if ((imu.state == IMU_STATE_WAIT_STILL) || (imu.state == IMU_STATE_CALIBRATING))
    {
        DisplayModule_RenderCalibScreen(&imu);
    }
    else
    {
        DisplayModule_RenderMainScreen(now_ms, &imu);
    }
}

/* 空闲态：处理按键并在达到刷新周期时渲染整帧缓冲后进入分页刷新 */
static void DisplayModule_StepIdle(uint32_t now_ms)
{
    DisplayModule_HandleKeys();

    if (!OLED_IsOnline())
    {
        s_last_probe_ms = now_ms;
        s_state = DISPLAY_STATE_OFFLINE_WAIT;
        return;
    }

    if ((uint32_t)(now_ms - s_last_frame_ms) < DISPLAY_REFRESH_INTERVAL_MS)
    {
        return;
    }

    s_last_frame_ms = now_ms;
    DisplayModule_RenderFrame(now_ms);
    s_flush_page = 0U;
    s_state = DISPLAY_STATE_FLUSH_PAGE;
}

/* 刷屏态：每次主循环仅刷新 1 页，避免阻塞平衡控制 */
static void DisplayModule_StepFlushPage(void)
{
    if (!OLED_FlushPage(s_flush_page))
    {
        s_state = DISPLAY_STATE_IDLE;
        return;
    }

    ++s_flush_page;
    if (s_flush_page >= OLED_PAGE_COUNT)
    {
        s_flush_page = 0U;
        s_state = DISPLAY_STATE_IDLE;
    }
}

/* 离线等待态：周期性尝试重新初始化 OLED */
static void DisplayModule_StepOfflineWait(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - s_last_probe_ms) < DISPLAY_REPROBE_INTERVAL_MS)
    {
        return;
    }

    s_last_probe_ms = now_ms;
    if (OLED_Init())
    {
        s_last_frame_ms = now_ms - DISPLAY_REFRESH_INTERVAL_MS;
        s_state = DISPLAY_STATE_IDLE;
    }
}

void DisplayModule_Init(void)
{
    uint32_t now_ms = BSP_TimeGetMs();

    s_last_frame_ms = now_ms - DISPLAY_REFRESH_INTERVAL_MS;
    s_last_probe_ms = now_ms;
    s_flush_page = 0U;
    s_state = OLED_IsOnline() ? DISPLAY_STATE_IDLE : DISPLAY_STATE_OFFLINE_WAIT;
}

/* 20ms 周期推进显示刷新与按键交互状态机 */
void DisplayModule_Process(void)
{
    uint32_t now_ms = BSP_TimeGetMs();

    switch (s_state)
    {
        case DISPLAY_STATE_IDLE:
            DisplayModule_StepIdle(now_ms);
            break;

        case DISPLAY_STATE_FLUSH_PAGE:
            DisplayModule_StepFlushPage();
            break;

        case DISPLAY_STATE_OFFLINE_WAIT:
            DisplayModule_StepOfflineWait(now_ms);
            break;

        default:
            s_state = DISPLAY_STATE_IDLE;
            break;
    }
}
