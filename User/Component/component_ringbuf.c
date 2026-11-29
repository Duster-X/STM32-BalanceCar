/**
 * @file    component_ringbuf.c
 * @brief   单生产者/单消费者无锁环形缓冲区实现
 */
#include "component_ringbuf.h"

#include <stddef.h>

void RingBuf_Init(RingBuf_t *rb, uint8_t *buf, uint16_t size)
{
    /* 预留 1 字节空位以区分队空（head == tail）与队满（next == tail），故容量至少为 2 */
    if ((rb == NULL) || (buf == NULL) || (size < 2U))
    {
        return;
    }

    rb->buf = buf;
    rb->size = size;
    rb->head = 0U;
    rb->tail = 0U;
}

/* 向环形缓冲区写入 1 字节，缓冲区满时返回 false */
bool RingBuf_Push(RingBuf_t *rb, uint8_t byte)
{
    uint16_t next;

    if ((rb == NULL) || (rb->buf == NULL) || (rb->size < 2U))
    {
        return false;
    }

    next = (uint16_t)((rb->head + 1U) % rb->size);
    if (next == rb->tail)
    {
        return false;
    }

    /* 单生产者无锁约定：先写入数据，再发布更新后的 head */
    rb->buf[rb->head] = byte;
    rb->head = next;
    return true;
}

/* 从环形缓冲区读取 1 字节，缓冲区为空时返回 false */
bool RingBuf_Pop(RingBuf_t *rb, uint8_t *out_byte)
{
    if ((rb == NULL) || (rb->buf == NULL) || (out_byte == NULL))
    {
        return false;
    }

    if (rb->head == rb->tail)
    {
        return false;
    }

    /* 单消费者无锁约定：先读取数据，再推进 tail 释放槽位 */
    *out_byte = rb->buf[rb->tail];
    rb->tail = (uint16_t)((rb->tail + 1U) % rb->size);
    return true;
}

uint16_t RingBuf_Count(const RingBuf_t *rb)
{
    uint16_t head;
    uint16_t tail;

    if ((rb == NULL) || (rb->size < 2U))
    {
        return 0U;
    }

    /* 先快照 volatile 指针，避免计算过程中并发修改导致回绕判断不一致 */
    head = rb->head;
    tail = rb->tail;
    if (head >= tail)
    {
        return (uint16_t)(head - tail);
    }
    return (uint16_t)(rb->size - tail + head);
}
