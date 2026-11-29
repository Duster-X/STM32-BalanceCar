/**
 * @file    balance_module.h
 * @brief   两轮自平衡控制模块接口声明（直立环/速度环/转向环串级控制）
 */
#ifndef BALANCE_MODULE_H
#define BALANCE_MODULE_H

/* 平衡控制状态枚举 */
typedef enum
{
    BAL_STATE_IDLE = 0,     /* 空闲状态：电机关闭，等待启动命令 */
    BAL_STATE_WAIT_UPRIGHT, /* 待直立状态：已使能，等待车身扶正 */
    BAL_STATE_ACTIVE,       /* 运行状态：闭环自平衡控制中 */
    BAL_STATE_FALLEN        /* 倾倒保护状态：已触发保护，电机关闭 */
} BalanceState_t;

/* 初始化平衡控制模块（默认进入空闲状态） */
void BalanceModule_Init(void);

/* 5ms 周期闭环平衡控制主流程 */
void BalanceModule_Process(void);

/* 使能平衡控制（进入待直立状态，扶正后切入闭环） */
void BalanceModule_Start(void);

/* 关闭平衡控制并立即停止电机 */
void BalanceModule_Stop(void);

/* 切换平衡控制启停状态 */
void BalanceModule_Toggle(void);

/* 获取当前平衡控制状态 */
BalanceState_t BalanceModule_GetState(void);

#endif
