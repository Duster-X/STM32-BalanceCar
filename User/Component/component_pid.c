/**
 * @file    component_pid.c
 * @brief   通用控制辅助函数实现（浮点限幅与对称死区补偿）
 */
#include "component_pid.h"

/* 饱和限幅：防止控制量或积分项越界 */
float PID_ClampF(float val, float min_val, float max_val)
{
    if (val > max_val)
    {
        return max_val;
    }
    if (val < min_val)
    {
        return min_val;
    }
    return val;
}

/* 对称死区补偿：有效控制量叠加死区偏移以克服电机静摩擦，微小抖动归零 */
float PID_ApplyDeadzone(float val, float deadzone, float min_act)
{
    if (val > min_act)
    {
        return val + deadzone;
    }
    if (val < -min_act)
    {
        return val - deadzone;
    }
    return 0.0f;
}
