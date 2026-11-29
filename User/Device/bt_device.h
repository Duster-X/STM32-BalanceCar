/**
 * @file    bt_device.h
 * @brief   蓝牙透传串口设备接口声明
 */
#ifndef BT_DEVICE_H
#define BT_DEVICE_H

#include <stdbool.h>
#include <stdint.h>

/* 初始化 JDY-31 蓝牙串口设备 */
void BtDevice_Init(void);

/* 非阻塞发送蓝牙数据，返回实际写入发送缓冲区的字节数 */
uint16_t BtDevice_Send(const uint8_t *data, uint16_t len);

/* 从蓝牙接收缓冲区读取 1 字节数据，有数据时返回 true */
bool BtDevice_ReadByte(uint8_t *out_byte);

#endif
