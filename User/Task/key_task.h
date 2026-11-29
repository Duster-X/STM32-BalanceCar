/**
 * @file    key_task.h
 * @brief   按键扫描周期任务接口声明
 */
#ifndef KEY_TASK_H
#define KEY_TASK_H

/* 按键扫描任务调度入口（5ms 周期） */
void key_task_run(void);

#endif /* KEY_TASK_H */
