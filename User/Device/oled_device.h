/**
 * @file    oled_device.h
 * @brief   1.3寸 I2C OLED 显示屏设备接口声明
 */
#ifndef OLED_DEVICE_H
#define OLED_DEVICE_H

#include <stdbool.h>
#include <stdint.h>

/* OLED 分辨率与分页参数（128x64，共 8 页） */
#define OLED_WIDTH              128U
#define OLED_HEIGHT             64U
#define OLED_PAGE_COUNT         8U

/* 默认列起始偏移：1.3 寸 OLED（兼容 SH1106）设为 2，标准 SSD1306 设为 0 */
#define OLED_DEFAULT_COL_OFFSET 2U

/* 通过 I2C1 初始化 OLED 控制器并清屏，离线返回 false */
bool OLED_Init(void);

/* 查询 OLED 是否在线 */
bool OLED_IsOnline(void);

/* 清空本地 RAM 显存缓冲区（全部像素置 0） */
void OLED_ClearBuffer(void);

/* 在指定页（0..7）绘制单个 6x8 ASCII 字符（invert: 1=反白） */
void OLED_DrawChar6x8(uint8_t x, uint8_t page, char ch, uint8_t invert);

/* 在指定页（0..7）绘制 6x8 ASCII 字符串（invert: 1=反白） */
void OLED_DrawString6x8(uint8_t x, uint8_t page, const char *str, uint8_t invert);

/* 将指定页（128 字节）从显存刷新到 OLED，供显示状态机分步调用 */
bool OLED_FlushPage(uint8_t page);

#endif /* OLED_DEVICE_H */
