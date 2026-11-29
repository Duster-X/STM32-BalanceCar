/**
 * @file    component_filter.c
 * @brief   一维二状态卡尔曼滤波器实现（姿态角度与陀螺仪零偏融合）
 */
#include "component_filter.h"

#include <stddef.h>

void Kalman1D_Init(Kalman1D_t *kf,
                   float init_angle,
                   float q_angle,
                   float q_bias,
                   float r_measure)
{
    if (kf == NULL)
    {
        return;
    }

    kf->angle = init_angle;
    kf->bias = 0.0f;

    kf->p[0][0] = 0.0f;
    kf->p[0][1] = 0.0f;
    kf->p[1][0] = 0.0f;
    kf->p[1][1] = 0.0f;

    kf->q_angle = q_angle;
    kf->q_bias = q_bias;
    kf->r_measure = r_measure;
}

float Kalman1D_Update(Kalman1D_t *kf,
                      float new_angle,
                      float new_rate,
                      float dt_s)
{
    float rate;
    float p00_temp;
    float p01_temp;
    float s;
    float k0;
    float k1;
    float y;

    if (kf == NULL)
    {
        return new_angle;
    }

    /* 1. 预测：积分去除零偏后的角速度，并更新先验误差协方差矩阵 */
    rate = new_rate - kf->bias;
    kf->angle += dt_s * rate;

    kf->p[0][0] += dt_s * (dt_s * kf->p[1][1] - kf->p[0][1] - kf->p[1][0] + kf->q_angle);
    kf->p[0][1] -= dt_s * kf->p[1][1];
    kf->p[1][0] -= dt_s * kf->p[1][1];
    kf->p[1][1] += kf->q_bias * dt_s;

    /* 2. 更新：计算卡尔曼增益，融合加速度计测量角度并修正后验协方差 */
    s = kf->p[0][0] + kf->r_measure;
    k0 = kf->p[0][0] / s;
    k1 = kf->p[1][0] / s;

    y = new_angle - kf->angle;
    kf->angle += k0 * y;
    kf->bias += k1 * y;

    p00_temp = kf->p[0][0];
    p01_temp = kf->p[0][1];

    kf->p[0][0] -= k0 * p00_temp;
    kf->p[0][1] -= k0 * p01_temp;
    kf->p[1][0] -= k1 * p00_temp;
    kf->p[1][1] -= k1 * p01_temp;

    return kf->angle;
}
