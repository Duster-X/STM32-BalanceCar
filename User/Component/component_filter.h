/**
 * @file    component_filter.h
 * @brief   一维二状态卡尔曼滤波器组件接口声明
 */
#ifndef COMPONENT_FILTER_H
#define COMPONENT_FILTER_H

typedef struct
{
    float angle;     /* 融合后的最优估计角度（度） */
    float bias;      /* 估计的陀螺仪零偏（度/秒） */
    float p[2][2];   /* 2x2 误差协方差矩阵 */
    float q_angle;   /* 角度过程噪声方差 */
    float q_bias;    /* 陀螺仪零偏过程噪声方差 */
    float r_measure; /* 加速度计角度测量噪声方差 */
} Kalman1D_t;

/* 初始化一维二状态卡尔曼滤波器 */
void Kalman1D_Init(Kalman1D_t *kf,
                   float init_angle,
                   float q_angle,
                   float q_bias,
                   float r_measure);

/* 使用加速度计角度和陀螺仪角速度更新卡尔曼滤波，返回滤波后角度 */
float Kalman1D_Update(Kalman1D_t *kf,
                      float new_angle,
                      float new_rate,
                      float dt_s);

#endif
