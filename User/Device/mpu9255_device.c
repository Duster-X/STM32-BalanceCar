/**
 * @file    mpu9255_device.c
 * @brief   MPU9255 六轴惯性传感器 I2C 驱动实现
 */
#include "mpu9255_device.h"

#include "bsp_i2c.h"
#include "bsp_time.h"

#include <stddef.h>

#define MPU_ADDR_AD0_LOW     0xD0U
#define MPU_ADDR_AD0_HIGH    0xD2U
#define MPU_I2C_TIMEOUT_MS   10U

#define MPU_REG_SMPLRT_DIV   0x19U
#define MPU_REG_CONFIG       0x1AU
#define MPU_REG_GYRO_CONFIG  0x1BU
#define MPU_REG_ACCEL_CONFIG 0x1CU
#define MPU_REG_ACCEL_CFG2   0x1DU
#define MPU_REG_INT_ENABLE   0x38U
#define MPU_REG_ACCEL_XOUT_H 0x3BU
#define MPU_REG_PWR_MGMT_1   0x6BU
#define MPU_REG_PWR_MGMT_2   0x6CU
#define MPU_REG_WHO_AM_I     0x75U

#define MPU_ID_MPU6050       0x68U
#define MPU_ID_MPU6500       0x70U
#define MPU_ID_MPU9250       0x71U
#define MPU_ID_MPU9255       0x73U

static bool s_imu_online = false;
static uint8_t s_dev_addr = MPU_ADDR_AD0_LOW;
static uint8_t s_chip_id = 0U;

static bool MPU9255_WriteReg(uint8_t reg, uint8_t val)
{
    return BSP_I2C_MemWrite(BSP_I2C_BUS_IMU,
                            s_dev_addr,
                            reg,
                            &val,
                            1U,
                            MPU_I2C_TIMEOUT_MS);
}

static bool MPU9255_ReadReg(uint8_t reg, uint8_t *val)
{
    return BSP_I2C_MemRead(BSP_I2C_BUS_IMU,
                           s_dev_addr,
                           reg,
                           val,
                           1U,
                           MPU_I2C_TIMEOUT_MS);
}

static void MPU9255_WaitMs(uint32_t ms)
{
    uint32_t start = BSP_TimeGetMs();
    while ((uint32_t)(BSP_TimeGetMs() - start) < ms)
    {
        /* 仅在 MPU9255_Init() 上电复位阶段使用阻塞等待 */
    }
}

static bool MPU9255_IsValidId(uint8_t id)
{
    return (id == MPU_ID_MPU9255) ||
           (id == MPU_ID_MPU9250) ||
           (id == MPU_ID_MPU6500) ||
           (id == MPU_ID_MPU6050);
}

/* 探测并初始化 MPU9255/6050 系列传感器（200Hz 采样率，±2000dps，±2g） */
bool MPU9255_Init(void)
{
    uint8_t who = 0U;
    bool found = false;
    const uint8_t addrs[2] = {MPU_ADDR_AD0_LOW, MPU_ADDR_AD0_HIGH};

    s_imu_online = false;
    s_chip_id = 0U;

    /* 轮询 AD0 低/高两个 I2C 地址并校验 WHO_AM_I */
    for (uint8_t i = 0U; i < 2U; ++i)
    {
        s_dev_addr = addrs[i];
        if (BSP_I2C_IsReady(BSP_I2C_BUS_IMU, s_dev_addr, 20U) &&
            MPU9255_ReadReg(MPU_REG_WHO_AM_I, &who) &&
            MPU9255_IsValidId(who))
        {
            s_chip_id = who;
            found = true;
            break;
        }
    }

    if (!found)
    {
        return false;
    }

    /* 复位器件并等待内部时钟稳定 */
    if (!MPU9255_WriteReg(MPU_REG_PWR_MGMT_1, 0x80U))
    {
        return false;
    }
    MPU9255_WaitMs(50U);

    /* 时钟源：选择 X 轴陀螺仪 PLL 作为参考时钟 */
    if (!MPU9255_WriteReg(MPU_REG_PWR_MGMT_1, 0x01U))
    {
        return false;
    }
    if (!MPU9255_WriteReg(MPU_REG_PWR_MGMT_2, 0x00U))
    {
        return false;
    }

    /* 采样率 200Hz：1kHz / (1 + 4) = 200Hz */
    if (!MPU9255_WriteReg(MPU_REG_SMPLRT_DIV, 0x04U))
    {
        return false;
    }

    /* 陀螺仪/温度数字低通滤波 (DLPF) 带宽约 41Hz */
    if (!MPU9255_WriteReg(MPU_REG_CONFIG, 0x03U))
    {
        return false;
    }

    /* 陀螺仪量程配置为 ±2000 dps */
    if (!MPU9255_WriteReg(MPU_REG_GYRO_CONFIG, 0x18U))
    {
        return false;
    }

    /* 加速度计量程配置为 ±2 g */
    if (!MPU9255_WriteReg(MPU_REG_ACCEL_CONFIG, 0x00U))
    {
        return false;
    }

    /* 加速度计 DLPF 约 41Hz（MPU6050 无此寄存器，跳过） */
    if (s_chip_id != MPU_ID_MPU6050)
    {
        (void)MPU9255_WriteReg(MPU_REG_ACCEL_CFG2, 0x03U);
    }

    /* 关闭中断引脚锁存与输出 */
    (void)MPU9255_WriteReg(MPU_REG_INT_ENABLE, 0x00U);

    s_imu_online = true;
    return true;
}

bool MPU9255_IsOnline(void)
{
    return s_imu_online;
}

uint8_t MPU9255_GetChipId(void)
{
    return s_chip_id;
}

/* 连读 14 字节传感器原始数据（三轴加速度、温度、三轴陀螺仪） */
bool MPU9255_ReadRaw(MPU9255_RawData_t *out_raw)
{
    uint8_t buf[14];

    if (!s_imu_online || (out_raw == NULL))
    {
        return false;
    }

    if (!BSP_I2C_MemRead(BSP_I2C_BUS_IMU,
                         s_dev_addr,
                         MPU_REG_ACCEL_XOUT_H,
                         buf,
                         14U,
                         MPU_I2C_TIMEOUT_MS))
    {
        return false;
    }

    /* 从 ACCEL_XOUT_H 起连续读取 14 字节（加速度、温度、陀螺仪），大端转小端 */
    out_raw->ax = (int16_t)(((uint16_t)buf[0] << 8U) | buf[1]);
    out_raw->ay = (int16_t)(((uint16_t)buf[2] << 8U) | buf[3]);
    out_raw->az = (int16_t)(((uint16_t)buf[4] << 8U) | buf[5]);
    out_raw->temp = (int16_t)(((uint16_t)buf[6] << 8U) | buf[7]);
    out_raw->gx = (int16_t)(((uint16_t)buf[8] << 8U) | buf[9]);
    out_raw->gy = (int16_t)(((uint16_t)buf[10] << 8U) | buf[11]);
    out_raw->gz = (int16_t)(((uint16_t)buf[12] << 8U) | buf[13]);

    return true;
}
