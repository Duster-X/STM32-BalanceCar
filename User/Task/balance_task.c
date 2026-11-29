/**
 * @file    balance_task.c
 * @brief   平衡控制周期任务实现（仅转发至平衡控制模块）
 */
#include "balance_task.h"

#include "balance_module.h"

/* 转发调用平衡控制模块单步处理 */
void balance_task_run(void)
{
    BalanceModule_Process();
}

