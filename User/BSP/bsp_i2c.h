/**
 * @file    bsp_i2c.h
 * @brief   板级 I2C 总线抽象接口声明（封装 I2C1 OLED 与 I2C2 IMU 读写）
 */
#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdbool.h>
#include <stdint.h>

/* 板级 I2C 总线通道及引脚映射 */
typedef enum
{
    BSP_I2C_BUS_OLED = 0, /* I2C1: PB8(SCL), PB9(SDA) */
    BSP_I2C_BUS_IMU,      /* I2C2: PB10(SCL), PB11(SDA) */
    BSP_I2C_BUS_COUNT
} BSP_I2CBus_t;

/* 初始化板级 I2C 抽象层（依赖 CubeMX 完成 I2C1/I2C2 外设初始化） */
void BSP_I2C_Init(void);

/* 探测从机应答：dev_addr 为 8 位左移地址（如 0x78），timeout_ms 单位 ms，应答成功返回 true */
bool BSP_I2C_IsReady(BSP_I2CBus_t bus, uint16_t dev_addr, uint32_t timeout_ms);

/* 向 8 位寄存器/控制字节写入数据：timeout_ms 单位 ms，成功返回 true */
bool BSP_I2C_MemWrite(BSP_I2CBus_t bus,
                      uint16_t dev_addr,
                      uint16_t mem_addr,
                      const uint8_t *data,
                      uint16_t len,
                      uint32_t timeout_ms);

/* 从 8 位寄存器地址读取数据：timeout_ms 单位 ms，成功返回 true */
bool BSP_I2C_MemRead(BSP_I2CBus_t bus,
                     uint16_t dev_addr,
                     uint16_t mem_addr,
                     uint8_t *data,
                     uint16_t len,
                     uint32_t timeout_ms);

#endif
