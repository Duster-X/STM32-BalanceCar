/**
 * @file    mpu9255_device.h
 * @brief   MPU9255 六轴惯性传感器设备接口声明
 */
#ifndef MPU9255_DEVICE_H
#define MPU9255_DEVICE_H

#include <stdbool.h>
#include <stdint.h>

/* 加速度计 (±2g) 与陀螺仪 (±2000dps) 灵敏度换算系数 */
#define MPU9255_ACCEL_LSB_PER_G   16384.0f
#define MPU9255_GYRO_LSB_PER_DPS  16.4f

typedef struct
{
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t temp;
    int16_t gx;
    int16_t gy;
    int16_t gz;
} MPU9255_RawData_t;

/* 探测并初始化 I2C2 上的 MPU9255（兼容 MPU9250/6500/6050） */
bool MPU9255_Init(void);

/* 查询 IMU 是否已初始化且在线 */
bool MPU9255_IsOnline(void);

/* 获取识别到的 WHO_AM_I 芯片 ID（MPU9255 为 0x73，离线返回 0x00） */
uint8_t MPU9255_GetChipId(void);

/* 连续读取 6 轴加速度/角速度及温度原始寄存器数据 */
bool MPU9255_ReadRaw(MPU9255_RawData_t *out_raw);

#endif
