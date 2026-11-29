/**
 * @file    component_pid.h
 * @brief   通用控制辅助组件接口声明（限幅与电机死区补偿）
 */
#ifndef COMPONENT_PID_H
#define COMPONENT_PID_H

/* 将浮点值限幅到 [min_val, max_val] 区间 */
float PID_ClampF(float val, float min_val, float max_val);

/* 对电机控制量施加对称死区补偿，绝对值不超过 min_act 时输出 0 */
float PID_ApplyDeadzone(float val, float deadzone, float min_act);

#endif
