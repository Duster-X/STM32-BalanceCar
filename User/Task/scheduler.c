/**
 * @file    scheduler.c
 * @brief   裸机协作式周期任务调度器实现（基于集中任务表与无符号 tick 差值）
 */
#include "scheduler.h"

#include "balance_task.h"
#include "comm_task.h"
#include "display_task.h"
#include "imu_task.h"
#include "key_task.h"

#include "bsp_time.h"

#include <stddef.h>
#include <stdint.h>

typedef struct
{
    void (*handler)(void);
    uint32_t period_ms;
    uint32_t last_run_ms;
} scheduler_task_t;

/* 任务表字段：任务入口函数、调度周期 (ms)、上次运行时间戳 (ms)
 * 表项顺序决定同一 tick 下的执行优先级
 */
static scheduler_task_t scheduler_tasks[] =
{
    {key_task_run,     5U,  0U},
    {comm_task_run,    5U,  0U},
    {imu_task_run,     5U,  0U},
    {balance_task_run, 5U,  0U},
    {display_task_run, 20U, 0U},
};

static const size_t scheduler_task_count =
    sizeof(scheduler_tasks) / sizeof(scheduler_tasks[0]);

/* 初始化各任务的上次运行时间戳，使首次进入主循环即可按周期触发 */
void scheduler_init(void)
{
    uint32_t now_ms = BSP_TimeGetMs();

    for (size_t i = 0U; i < scheduler_task_count; ++i)
    {
        scheduler_tasks[i].last_run_ms = now_ms - scheduler_tasks[i].period_ms;
    }
}

/* 每轮主循环读取一次系统时间并依次触发到期的周期任务 */
void scheduler_run(void)
{
    uint32_t now_ms = BSP_TimeGetMs();

    for (size_t i = 0U; i < scheduler_task_count; ++i)
    {
        scheduler_task_t *task = &scheduler_tasks[i];

        if ((uint32_t)(now_ms - task->last_run_ms) < task->period_ms)
        {
            continue;
        }

        task->last_run_ms = now_ms;
        task->handler();
    }
}
