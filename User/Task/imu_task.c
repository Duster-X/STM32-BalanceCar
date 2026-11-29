/**
 * @file    imu_task.c
 * @brief   IMU 姿态解算周期任务实现（仅转发至 IMU 模块）
 */
#include "imu_task.h"

#include "imu_module.h"

/* 转发调用 IMU 模块单步处理 */
void imu_task_run(void)
{
    ImuModule_Process();
}
