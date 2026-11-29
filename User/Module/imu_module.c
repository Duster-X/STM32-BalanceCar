/**
 * @file    imu_module.c
 * @brief   IMU 姿态解算与非阻塞陀螺仪零偏标定模块实现
 */
#include "imu_module.h"

#include "bsp_time.h"
#include "component_filter.h"
#include "mpu9255_device.h"

#include <math.h>
#include <stddef.h>

#define IMU_RAD_TO_DEG          57.2957795f
#define IMU_CALIB_WAIT_MS       3000U
#define IMU_CALIB_SAMPLES       100U
#define IMU_REPROBE_INTERVAL_MS 500U

/* 两轮平衡车卡尔曼滤波器过程与观测噪声参数 */
#define IMU_KF_Q_ANGLE          0.001f
#define IMU_KF_Q_BIAS           0.003f
#define IMU_KF_R_MEASURE        0.03f

static ImuData_t s_imu;
static Kalman1D_t s_kalman;

static int32_t s_gyro_sum[3];
static float s_gyro_bias[3];
static uint16_t s_calib_count = 0U;
static uint32_t s_calib_wait_start_ms = 0U;
static uint32_t s_last_update_ms = 0U;
static uint32_t s_last_probe_ms = 0U;

static float ImuModule_ComputeAccPitch(const MPU9255_RawData_t *raw, ImuPitchAxis_t axis)
{
    if (axis == IMU_AXIS_Y_FORWARD)
    {
        return atan2f((float)raw->ay, (float)raw->az) * IMU_RAD_TO_DEG;
    }
    return atan2f(-(float)raw->ax, (float)raw->az) * IMU_RAD_TO_DEG;
}

static float ImuModule_ComputeGyroPitch(const MPU9255_RawData_t *raw, ImuPitchAxis_t axis)
{
    if (axis == IMU_AXIS_Y_FORWARD)
    {
        return ((float)raw->gx - s_gyro_bias[0]) / MPU9255_GYRO_LSB_PER_DPS;
    }
    return ((float)raw->gy - s_gyro_bias[1]) / MPU9255_GYRO_LSB_PER_DPS;
}

static void ImuModule_BeginSampling(void)
{
    s_gyro_sum[0] = 0;
    s_gyro_sum[1] = 0;
    s_gyro_sum[2] = 0;
    s_calib_count = 0U;
    s_imu.calib_wait_sec = 0U;
    s_imu.state = IMU_STATE_CALIBRATING;
}

void ImuModule_Init(void)
{
    uint32_t now_ms = BSP_TimeGetMs();

    s_imu.axis = IMU_AXIS_X_FORWARD;
    s_imu.chip_id = MPU9255_GetChipId();
    s_imu.calib_wait_sec = 0U;
    s_imu.pitch_deg = 0.0f;
    s_imu.acc_pitch_deg = 0.0f;
    s_imu.pitch_rate_dps = 0.0f;
    s_imu.yaw_rate_dps = 0.0f;
    s_imu.raw_ax = 0;
    s_imu.raw_ay = 0;
    s_imu.raw_az = 0;
    s_imu.raw_gx = 0;
    s_imu.raw_gy = 0;
    s_imu.raw_gz = 0;

    s_gyro_bias[0] = 0.0f;
    s_gyro_bias[1] = 0.0f;
    s_gyro_bias[2] = 0.0f;
    s_calib_count = 0U;
    s_calib_wait_start_ms = now_ms;
    s_last_update_ms = now_ms;
    s_last_probe_ms = now_ms;

    Kalman1D_Init(&s_kalman, 0.0f, IMU_KF_Q_ANGLE, IMU_KF_Q_BIAS, IMU_KF_R_MEASURE);

    /* 上电不自动标定，避免开机手持晃动污染零偏 */
    s_imu.state = MPU9255_IsOnline() ? IMU_STATE_RUNNING : IMU_STATE_OFFLINE;
}

void ImuModule_StartCalibration(void)
{
    if (!MPU9255_IsOnline())
    {
        return;
    }

    s_calib_wait_start_ms = BSP_TimeGetMs();
    s_imu.calib_wait_sec = (uint8_t)(IMU_CALIB_WAIT_MS / 1000U);
    s_imu.state = IMU_STATE_WAIT_STILL;
}

void ImuModule_TogglePitchAxis(void)
{
    s_imu.axis = (s_imu.axis == IMU_AXIS_X_FORWARD) ? IMU_AXIS_Y_FORWARD : IMU_AXIS_X_FORWARD;
    Kalman1D_Init(&s_kalman, s_imu.acc_pitch_deg, IMU_KF_Q_ANGLE, IMU_KF_Q_BIAS, IMU_KF_R_MEASURE);
}

/* 5ms 周期读取六轴数据并推进离线重连、标定及卡尔曼融合状态机 */
void ImuModule_Process(void)
{
    uint32_t now_ms = BSP_TimeGetMs();
    MPU9255_RawData_t raw;

    /* 离线状态：周期重连探测 */
    if (s_imu.state == IMU_STATE_OFFLINE)
    {
        if ((uint32_t)(now_ms - s_last_probe_ms) >= IMU_REPROBE_INTERVAL_MS)
        {
            s_last_probe_ms = now_ms;
            if (MPU9255_Init())
            {
                s_imu.chip_id = MPU9255_GetChipId();
                s_last_update_ms = now_ms;
                s_imu.state = IMU_STATE_RUNNING;
            }
        }
        return;
    }

    if (!MPU9255_ReadRaw(&raw))
    {
        s_imu.state = IMU_STATE_OFFLINE;
        s_imu.chip_id = 0U;
        s_last_probe_ms = now_ms;
        return;
    }

    s_imu.raw_ax = raw.ax;
    s_imu.raw_ay = raw.ay;
    s_imu.raw_az = raw.az;
    s_imu.raw_gx = (int16_t)(raw.gx - (int16_t)lroundf(s_gyro_bias[0]));
    s_imu.raw_gy = (int16_t)(raw.gy - (int16_t)lroundf(s_gyro_bias[1]));
    s_imu.raw_gz = (int16_t)(raw.gz - (int16_t)lroundf(s_gyro_bias[2]));

    s_imu.acc_pitch_deg = ImuModule_ComputeAccPitch(&raw, s_imu.axis);

    /* 静止等待阶段：3 秒倒计时结束后开始采样 */
    if (s_imu.state == IMU_STATE_WAIT_STILL)
    {
        uint32_t elapsed = (uint32_t)(now_ms - s_calib_wait_start_ms);
        if (elapsed >= IMU_CALIB_WAIT_MS)
        {
            ImuModule_BeginSampling();
        }
        else
        {
            uint32_t rem_ms = IMU_CALIB_WAIT_MS - elapsed;
            s_imu.calib_wait_sec = (uint8_t)((rem_ms + 999U) / 1000U);
        }
        return;
    }

    /* 零偏采样阶段：累计 100 帧陀螺仪均值并重置卡尔曼状态 */
    if (s_imu.state == IMU_STATE_CALIBRATING)
    {
        s_gyro_sum[0] += (int32_t)raw.gx;
        s_gyro_sum[1] += (int32_t)raw.gy;
        s_gyro_sum[2] += (int32_t)raw.gz;
        ++s_calib_count;

        if (s_calib_count >= IMU_CALIB_SAMPLES)
        {
            s_gyro_bias[0] = (float)s_gyro_sum[0] / (float)IMU_CALIB_SAMPLES;
            s_gyro_bias[1] = (float)s_gyro_sum[1] / (float)IMU_CALIB_SAMPLES;
            s_gyro_bias[2] = (float)s_gyro_sum[2] / (float)IMU_CALIB_SAMPLES;

            Kalman1D_Init(&s_kalman,
                          s_imu.acc_pitch_deg,
                          IMU_KF_Q_ANGLE,
                          IMU_KF_Q_BIAS,
                          IMU_KF_R_MEASURE);
            s_last_update_ms = now_ms;
            s_imu.state = IMU_STATE_RUNNING;
        }
        return;
    }

    /* 运行阶段：一维卡尔曼姿态解算 */
    {
        uint32_t dt_ms = (uint32_t)(now_ms - s_last_update_ms);
        float dt_s;

        s_last_update_ms = now_ms;
        if (dt_ms < 2U)
        {
            dt_ms = 5U;
        }
        else if (dt_ms > 50U)
        {
            dt_ms = 50U;
        }
        dt_s = (float)dt_ms * 0.001f;

        s_imu.pitch_rate_dps = ImuModule_ComputeGyroPitch(&raw, s_imu.axis);
        s_imu.yaw_rate_dps = ((float)raw.gz - s_gyro_bias[2]) / MPU9255_GYRO_LSB_PER_DPS;
        s_imu.pitch_deg = Kalman1D_Update(&s_kalman,
                                          s_imu.acc_pitch_deg,
                                          s_imu.pitch_rate_dps,
                                          dt_s);
    }
}

void ImuModule_GetData(ImuData_t *out_data)
{
    if (out_data == NULL)
    {
        return;
    }
    *out_data = s_imu;
}
