/**
 * @file    imu_task.h
 * @brief   IMU 姿态解算周期任务接口声明
 */
#ifndef IMU_TASK_H
#define IMU_TASK_H

/* IMU 任务调度入口（5ms 周期） */
void imu_task_run(void);

#endif /* IMU_TASK_H */
