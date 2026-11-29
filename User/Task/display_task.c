/**
 * @file    display_task.c
 * @brief   显示刷新周期任务实现（仅转发至显示模块）
 */
#include "display_task.h"

#include "display_module.h"

/* 转发调用显示模块单步处理 */
void display_task_run(void)
{
    DisplayModule_Process();
}
