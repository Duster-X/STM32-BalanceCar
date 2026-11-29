/**
 * @file    component_ringbuf.h
 * @brief   单生产者/单消费者无锁环形缓冲区组件接口声明
 */
#ifndef COMPONENT_RINGBUF_H
#define COMPONENT_RINGBUF_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint8_t *buf;           /* 外部提供的底层字节数组 */
    uint16_t size;          /* 缓冲区总容量（实际可用容量为 size - 1） */
    volatile uint16_t head; /* 写指针（仅由单生产者更新） */
    volatile uint16_t tail; /* 读指针（仅由单消费者更新） */
} RingBuf_t;

/* 使用外部存储初始化环形缓冲区 */
void RingBuf_Init(RingBuf_t *rb, uint8_t *buf, uint16_t size);

/* 写入单个字节（适用于单生产者中断上下文无锁调用），满时返回 false */
bool RingBuf_Push(RingBuf_t *rb, uint8_t byte);

/* 读取单个字节（适用于单消费者上下文无锁调用），空时返回 false */
bool RingBuf_Pop(RingBuf_t *rb, uint8_t *out_byte);

/* 获取当前可读字节数 */
uint16_t RingBuf_Count(const RingBuf_t *rb);

#endif
