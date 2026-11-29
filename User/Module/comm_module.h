/**
 * @file    comm_module.h
 * @brief   蓝牙串口通信与上位机遥测/调参协议模块接口声明
 */
#ifndef COMM_MODULE_H
#define COMM_MODULE_H

#include <stdbool.h>
#include <stdint.h>

/* 下行命令字（上位机 -> STM32） */
#define COMM_CMD_HEARTBEAT   0x01U  /* 心跳包 */
#define COMM_CMD_DRIVE       0x02U  /* 遥控速度与转向指令 */
#define COMM_CMD_CAR_CTRL    0x03U  /* 整车控制指令 */
#define COMM_CMD_SET_PID     0x04U  /* 设置 PID 参数 */
#define COMM_CMD_GET_PID     0x05U  /* 读取 PID 参数 */

/* 上行响应字（STM32 -> 上位机） */
#define COMM_RSP_TELEMETRY   0x81U  /* 周期遥测数据包 */
#define COMM_RSP_PID         0x84U  /* PID 参数应答 */

/* CAR_CTRL 控制动作码 */
#define COMM_ACT_STOP        0U     /* 停止平衡与电机 */
#define COMM_ACT_START_BAL   1U     /* 启动平衡控制 */
#define COMM_ACT_CALIB_IMU   2U     /* 触发 IMU 零偏标定 */
#define COMM_ACT_ZERO_ENC    3U     /* 编码器计数清零 */
#define COMM_ACT_TOGGLE_AXIS 4U     /* 切换俯仰角安装轴向 */

/* 可通过蓝牙在线调整的 PID 参数结构体 */
typedef struct
{
    float bal_kp;           /* 直立环 Kp */
    float bal_kd;           /* 直立环 Kd */
    float vel_kp;           /* 速度环 Kp */
    float vel_ki;           /* 速度环 Ki */
    float turn_kp;          /* 转向环 Kp */
    float turn_kd;          /* 转向环 Kd */
    float mech_zero_deg;    /* 机械零点倾角（度） */
} CommPidParams_t;

/* 蓝牙通信与遥控状态结构体 */
typedef struct
{
    bool link_active;       /* 通信链路是否在线 */
    int16_t remote_speed;   /* 遥控目标速度 */
    int16_t remote_turn;    /* 遥控目标转向 */
    uint32_t rx_frames;     /* 累计接收帧数 */
    uint32_t tx_frames;     /* 累计发送帧数 */
} CommStatus_t;

/* 初始化蓝牙通信模块 */
void CommModule_Init(void);

/* 非阻塞接收帧解析与 20Hz 遥测定时上报 */
void CommModule_Process(void);

/* 获取当前蓝牙链路及遥控指令状态 */
void CommModule_GetStatus(CommStatus_t *out_status);

/* 蓝牙下发的平衡启停待处理命令 */
typedef enum
{
    COMM_BAL_CMD_NONE = 0,  /* 无待处理命令 */
    COMM_BAL_CMD_START,     /* 请求启动平衡 */
    COMM_BAL_CMD_STOP       /* 请求停止平衡 */
} CommBalCmd_t;

/* 取出并清除待处理的平衡启停命令 */
CommBalCmd_t CommModule_ConsumeBalanceCmd(void);

/* 获取当前 PID 参数 */
void CommModule_GetPidParams(CommPidParams_t *out_pid);

#endif
