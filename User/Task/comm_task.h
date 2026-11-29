/**
 * @file    comm_task.h
 * @brief   串口通信周期任务接口声明
 */
#ifndef COMM_TASK_H
#define COMM_TASK_H

/* 通信任务调度入口（5ms 周期） */
void comm_task_run(void);

#endif /* COMM_TASK_H */
