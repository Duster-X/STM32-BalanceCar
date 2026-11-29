/**
 * @file    comm_task.c
 * @brief   串口通信周期任务实现（仅转发至通信模块）
 */
#include "comm_task.h"

#include "comm_module.h"

/* 转发调用通信模块单步处理 */
void comm_task_run(void)
{
    CommModule_Process();
}
