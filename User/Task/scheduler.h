/**
 * @file    scheduler.h
 * @brief   裸机协作式周期任务调度器接口声明
 */
#ifndef SCHEDULER_H
#define SCHEDULER_H

/* 初始化任务调度器时间基准 */
void scheduler_init(void);

/* 执行一轮周期任务调度（非阻塞，由主循环持续调用） */
void scheduler_run(void);

#endif /* SCHEDULER_H */
