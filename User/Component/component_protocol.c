/**
 * @file    component_protocol.c
 * @brief   通用二进制串口协议解析与组帧实现
 */
#include "component_protocol.h"

#include <stddef.h>
#include <string.h>

void Protocol_ParserInit(ProtoParser_t *parser)
{
    if (parser == NULL)
    {
        return;
    }

    parser->state = PROTO_PARSE_SOF0;
    parser->cmd = 0U;
    parser->len = 0U;
    parser->idx = 0U;
    parser->checksum = 0U;
}

/* 逐字节驱动协议解析状态机，收到完整有效帧时返回 true */
bool Protocol_ParserFeed(ProtoParser_t *parser, uint8_t byte)
{
    if (parser == NULL)
    {
        return false;
    }

    switch (parser->state)
    {
        /* 帧头同步：连续收到 0xAA 0x55 后进入命令解析；若 SOF1 处收到 0xAA 则保持在 SOF1 */
        case PROTO_PARSE_SOF0:
            if (byte == PROTO_SOF_0)
            {
                parser->state = PROTO_PARSE_SOF1;
            }
            break;

        case PROTO_PARSE_SOF1:
            if (byte == PROTO_SOF_1)
            {
                parser->state = PROTO_PARSE_CMD;
            }
            else if (byte != PROTO_SOF_0)
            {
                parser->state = PROTO_PARSE_SOF0;
            }
            break;

        case PROTO_PARSE_CMD:
            parser->cmd = byte;
            parser->checksum = byte;
            parser->state = PROTO_PARSE_LEN;
            break;

        /* 长度超限则丢弃并复位状态机；空负载帧直接跳转校验阶段 */
        case PROTO_PARSE_LEN:
            if (byte > PROTO_MAX_PAYLOAD)
            {
                parser->state = PROTO_PARSE_SOF0;
            }
            else
            {
                parser->len = byte;
                parser->checksum ^= byte;
                parser->idx = 0U;
                parser->state = (byte == 0U) ? PROTO_PARSE_CHECKSUM : PROTO_PARSE_PAYLOAD;
            }
            break;

        case PROTO_PARSE_PAYLOAD:
            parser->payload[parser->idx++] = byte;
            parser->checksum ^= byte;
            if (parser->idx >= parser->len)
            {
                parser->state = PROTO_PARSE_CHECKSUM;
            }
            break;

        /* 无论校验是否通过均复位状态机，校验匹配则上报完整帧 */
        case PROTO_PARSE_CHECKSUM:
            parser->state = PROTO_PARSE_SOF0;
            if (byte == parser->checksum)
            {
                return true;
            }
            break;

        default:
            parser->state = PROTO_PARSE_SOF0;
            break;
    }

    return false;
}

uint16_t Protocol_BuildFrame(uint8_t cmd,
                             const uint8_t *payload,
                             uint8_t len,
                             uint8_t *out_buf)
{
    uint8_t sum;

    if ((out_buf == NULL) || (len > PROTO_MAX_PAYLOAD))
    {
        return 0U;
    }
    if ((len > 0U) && (payload == NULL))
    {
        return 0U;
    }

    out_buf[0] = PROTO_SOF_0;
    out_buf[1] = PROTO_SOF_1;
    out_buf[2] = cmd;
    out_buf[3] = len;

    sum = (uint8_t)(cmd ^ len);
    for (uint8_t i = 0U; i < len; ++i)
    {
        out_buf[4U + i] = payload[i];
        sum ^= payload[i];
    }

    out_buf[4U + len] = sum;
    return (uint16_t)(5U + len);
}
