/**
 * @file    oled_device.c
 * @brief   SSD1306 128x64 OLED 显示屏驱动与显存绘制实现
 */
#include "oled_device.h"

#include "bsp_i2c.h"
#include "oled_font.h"

#include <string.h>

#define OLED_I2C_ADDR     0x78U
#define OLED_CTRL_CMD     0x00U
#define OLED_CTRL_DATA    0x40U
#define OLED_I2C_TIMEOUT  10U

static uint8_t s_framebuffer[OLED_PAGE_COUNT][OLED_WIDTH];
static bool s_oled_online = false;
static uint8_t s_col_offset = OLED_DEFAULT_COL_OFFSET;

/* OLED 初始化命令序列 */
static const uint8_t s_init_cmds[] =
{
    0xAEU,        /* 关闭显示 */
    0xD5U, 0x80U, /* 设置显示时钟分频与振荡器频率 */
    0xA8U, 0x3FU, /* 设置复用率 (1~64) */
    0xD3U, 0x00U, /* 设置显示偏移为 0 */
    0x40U,        /* 设置起始行为 0 */
    0x8DU, 0x14U, /* 使能内部电荷泵 */
    0x20U, 0x02U, /* 设置为页地址模式 */
    0xA1U,        /* 段重映射：列 127 映射到 SEG0 */
    0xC8U,        /* COM 扫描方向：上下翻转（从上到下） */
    0xDAU, 0x12U, /* COM 引脚硬件配置 */
    0x81U, 0xCFU, /* 设置对比度 */
    0xD9U, 0xF1U, /* 设置预充电周期 */
    0xDBU, 0x30U, /* 设置 VCOMH 电压倍率 */
    0xA4U,        /* 恢复全局显示跟随显存内容 */
    0xA6U,        /* 正常显示（非反显） */
    0xAFU         /* 开启显示 */
};

static bool OLED_WriteCmd(uint8_t cmd)
{
    return BSP_I2C_MemWrite(BSP_I2C_BUS_OLED,
                            OLED_I2C_ADDR,
                            OLED_CTRL_CMD,
                            &cmd,
                            1U,
                            OLED_I2C_TIMEOUT);
}

/* 设置页地址与列地址（叠加屏幕列偏移 s_col_offset） */
static bool OLED_SetCursor(uint8_t page, uint8_t col)
{
    uint8_t real_col = (uint8_t)(col + s_col_offset);
    uint8_t cmds[3];

    cmds[0] = (uint8_t)(0xB0U | (page & 0x07U));
    cmds[1] = (uint8_t)(0x00U | (real_col & 0x0FU));
    cmds[2] = (uint8_t)(0x10U | ((real_col >> 4U) & 0x0FU));

    return BSP_I2C_MemWrite(BSP_I2C_BUS_OLED,
                            OLED_I2C_ADDR,
                            OLED_CTRL_CMD,
                            cmds,
                            3U,
                            OLED_I2C_TIMEOUT);
}

/* 探测并初始化 SSD1306/SH1106 128x64 OLED 屏幕 */
bool OLED_Init(void)
{
    OLED_ClearBuffer();

    if (!BSP_I2C_IsReady(BSP_I2C_BUS_OLED, OLED_I2C_ADDR, 20U))
    {
        s_oled_online = false;
        return false;
    }

    for (uint16_t i = 0U; i < (sizeof(s_init_cmds) / sizeof(s_init_cmds[0])); ++i)
    {
        if (!OLED_WriteCmd(s_init_cmds[i]))
        {
            s_oled_online = false;
            return false;
        }
    }

    s_oled_online = true;

    /* 上电初始化后逐页清空物理 GDDRAM */
    for (uint8_t p = 0U; p < OLED_PAGE_COUNT; ++p)
    {
        (void)OLED_FlushPage(p);
    }

    return true;
}

bool OLED_IsOnline(void)
{
    return s_oled_online;
}

void OLED_ClearBuffer(void)
{
    memset(s_framebuffer, 0, sizeof(s_framebuffer));
}

/* 在指定像素列与页位置绘制 6x8 ASCII 字符（支持反白） */
void OLED_DrawChar6x8(uint8_t x, uint8_t page, char ch, uint8_t invert)
{
    uint8_t idx;

    if ((page >= OLED_PAGE_COUNT) || (x > (OLED_WIDTH - 6U)))
    {
        return;
    }

    if ((ch < 0x20) || (ch > 0x7E))
    {
        ch = '?';
    }

    idx = (uint8_t)(ch - 0x20);
    for (uint8_t col = 0U; col < 6U; ++col)
    {
        uint8_t byte_val = oled_font_6x8[idx][col];
        if (invert != 0U)
        {
            byte_val = (uint8_t)(~byte_val);
        }
        s_framebuffer[page][x + col] = byte_val;
    }
}

/* 在指定像素列与页位置绘制 6x8 ASCII 字符串（超出屏幕宽度截断） */
void OLED_DrawString6x8(uint8_t x, uint8_t page, const char *str, uint8_t invert)
{
    if (str == NULL)
    {
        return;
    }

    while ((*str != '\0') && (x <= (OLED_WIDTH - 6U)))
    {
        OLED_DrawChar6x8(x, page, *str, invert);
        x = (uint8_t)(x + 6U);
        ++str;
    }
}

/* 整页刷新：发送页起始地址后一次性写入该页 128 字节显存 */
bool OLED_FlushPage(uint8_t page)
{
    if (!s_oled_online || (page >= OLED_PAGE_COUNT))
    {
        return false;
    }

    if (!OLED_SetCursor(page, 0U))
    {
        return false;
    }

    return BSP_I2C_MemWrite(BSP_I2C_BUS_OLED,
                            OLED_I2C_ADDR,
                            OLED_CTRL_DATA,
                            s_framebuffer[page],
                            OLED_WIDTH,
                            OLED_I2C_TIMEOUT);
}
