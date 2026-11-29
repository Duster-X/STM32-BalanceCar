/**
 * @file    oled_font.h
 * @brief   OLED 6x8 ASCII 点阵字库声明
 */
#ifndef OLED_FONT_H
#define OLED_FONT_H

#include <stdint.h>

/* 6x8 ASCII 字模表，覆盖字符 0x20 (' ') 至 0x7E ('~') */
extern const uint8_t oled_font_6x8[][6];

#endif
