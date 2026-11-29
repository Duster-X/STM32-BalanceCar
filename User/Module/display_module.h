/**
 * @file    display_module.h
 * @brief   OLED 显示与按键菜单交互模块接口声明
 */
#ifndef DISPLAY_MODULE_H
#define DISPLAY_MODULE_H

/* 初始化显示模块状态机 */
void DisplayModule_Init(void);

/* 非阻塞显示刷新状态机单步处理 */
void DisplayModule_Process(void);

#endif
