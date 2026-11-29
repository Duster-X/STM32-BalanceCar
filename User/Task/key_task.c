/**
 * @file    key_task.c
 * @brief   按键扫描周期任务实现（仅转发至按键模块）
 */
#include "key_task.h"

#include "key_module.h"

/* 转发调用按键模块单步处理 */
void key_task_run(void)
{
    KeyModule_Process();
}
