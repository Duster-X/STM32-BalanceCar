/**
 * @file    bsp_i2c.c
 * @brief   板级 I2C 总线读写封装实现（I2C1 用于 OLED，I2C2 用于 IMU）
 */
#include "bsp_i2c.h"

#include "main.h"

extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c2;

static I2C_HandleTypeDef *BSP_I2C_GetHandle(BSP_I2CBus_t bus)
{
    switch (bus)
    {
        case BSP_I2C_BUS_OLED:
            return &hi2c1;

        case BSP_I2C_BUS_IMU:
            return &hi2c2;

        default:
            return NULL;
    }
}

void BSP_I2C_Init(void)
{
    /* I2C1 与 I2C2 外设硬件及引脚均由 CubeMX 生成的 MX_I2C1_Init() 和 MX_I2C2_Init() 初始化 */
}

bool BSP_I2C_IsReady(BSP_I2CBus_t bus, uint16_t dev_addr, uint32_t timeout_ms)
{
    I2C_HandleTypeDef *hi2c = BSP_I2C_GetHandle(bus);
    if (hi2c == NULL)
    {
        return false;
    }

    /* 阻塞探测从机 ACK，最多重试 2 次，单次等待不超过 timeout_ms */
    return (HAL_I2C_IsDeviceReady(hi2c, dev_addr, 2U, timeout_ms) == HAL_OK);
}

bool BSP_I2C_MemWrite(BSP_I2CBus_t bus,
                      uint16_t dev_addr,
                      uint16_t mem_addr,
                      const uint8_t *data,
                      uint16_t len,
                      uint32_t timeout_ms)
{
    I2C_HandleTypeDef *hi2c = BSP_I2C_GetHandle(bus);
    if ((hi2c == NULL) || (data == NULL) || (len == 0U))
    {
        return false;
    }

    /* 阻塞式 8 位寄存器写时序，需合理设置 timeout_ms 避免总线卡死导致长时间阻塞 */
    return (HAL_I2C_Mem_Write(hi2c,
                              dev_addr,
                              mem_addr,
                              I2C_MEMADD_SIZE_8BIT,
                              (uint8_t *)data,
                              len,
                              timeout_ms) == HAL_OK);
}

bool BSP_I2C_MemRead(BSP_I2CBus_t bus,
                     uint16_t dev_addr,
                     uint16_t mem_addr,
                     uint8_t *data,
                     uint16_t len,
                     uint32_t timeout_ms)
{
    I2C_HandleTypeDef *hi2c = BSP_I2C_GetHandle(bus);
    if ((hi2c == NULL) || (data == NULL) || (len == 0U))
    {
        return false;
    }

    /* 阻塞式 8 位寄存器读时序，超时时间由 timeout_ms 限制 */
    return (HAL_I2C_Mem_Read(hi2c,
                             dev_addr,
                             mem_addr,
                             I2C_MEMADD_SIZE_8BIT,
                             data,
                             len,
                             timeout_ms) == HAL_OK);
}
