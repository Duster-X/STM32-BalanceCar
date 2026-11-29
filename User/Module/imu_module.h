/**
 * @file    imu_module.h
 * @brief   IMU 姿态解算与陀螺仪零偏标定模块接口声明
 */
#ifndef IMU_MODULE_H
#define IMU_MODULE_H

#include <stdbool.h>
#include <stdint.h>

/* IMU 运行状态枚举 */
typedef enum
{
    IMU_STATE_OFFLINE = 0,  /* 传感器离线 */
    IMU_STATE_WAIT_STILL,   /* 标定前静止倒计时等待 */
    IMU_STATE_CALIBRATING,  /* 正在采集陀螺仪零偏样本 */
    IMU_STATE_RUNNING       /* 正常运行并输出融合姿态 */
} ImuState_t;

/* 俯仰角安装轴向模式 */
typedef enum
{
    IMU_AXIS_X_FORWARD = 0, /* X 轴朝前：atan2(-ax, az) 求俯仰角，gy 为角速度 */
    IMU_AXIS_Y_FORWARD      /* Y 轴朝前：atan2(ay, az) 求俯仰角，gx 为角速度 */
} ImuPitchAxis_t;

/* IMU 姿态与原始传感器数据结构体 */
typedef struct
{
    ImuState_t state;       /* 当前 IMU 状态 */
    ImuPitchAxis_t axis;    /* 当前俯仰角轴向 */
    uint8_t chip_id;        /* 芯片 ID */
    uint8_t calib_wait_sec; /* 标定静止等待剩余秒数 */
    float pitch_deg;        /* 卡尔曼融合后的俯仰角（度） */
    float acc_pitch_deg;    /* 加速度计解算的俯仰角（度） */
    float pitch_rate_dps;   /* 俯仰角速度（度/秒） */
    float yaw_rate_dps;     /* 偏航角速度（度/秒） */
    int16_t raw_ax;
    int16_t raw_ay;
    int16_t raw_az;
    int16_t raw_gx;
    int16_t raw_gy;
    int16_t raw_gz;
} ImuData_t;

/* 初始化 IMU 模块（上电直接进入运行态，不执行开机零偏标定） */
void ImuModule_Init(void);

/* 5ms 周期读取 IMU 数据并执行卡尔曼姿态融合 */
void ImuModule_Process(void);

/* 启动延迟陀螺仪零偏标定（先静止等待 3 秒再采样） */
void ImuModule_StartCalibration(void);

/* 切换俯仰角解算轴向（X 轴朝前 / Y 轴朝前） */
void ImuModule_TogglePitchAxis(void);

/* 获取最新 IMU 状态、融合角度及六轴原始数据 */
void ImuModule_GetData(ImuData_t *out_data);

#endif
