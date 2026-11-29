/**
 * @file    component_protocol.h
 * @brief   通用二进制串口帧协议解析与打包组件接口声明
 */
#ifndef COMPONENT_PROTOCOL_H
#define COMPONENT_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define PROTO_SOF_0        0xAAU
#define PROTO_SOF_1        0x55U
#define PROTO_MAX_PAYLOAD  48U
#define PROTO_MAX_FRAME    (PROTO_MAX_PAYLOAD + 5U)

typedef enum
{
    PROTO_PARSE_SOF0 = 0, /* 等待帧头字节 0xAA */
    PROTO_PARSE_SOF1,     /* 等待帧头字节 0x55 */
    PROTO_PARSE_CMD,      /* 接收命令字 */
    PROTO_PARSE_LEN,      /* 接收负载长度 */
    PROTO_PARSE_PAYLOAD,  /* 接收负载数据 */
    PROTO_PARSE_CHECKSUM  /* 接收并校验异或和 */
} ProtoParseState_t;

typedef struct
{
    ProtoParseState_t state;             /* 解析状态机当前状态 */
    uint8_t cmd;                         /* 当前帧命令字 */
    uint8_t len;                         /* 当前帧负载长度 */
    uint8_t idx;                         /* 已接收负载字节索引 */
    uint8_t checksum;                    /* 累积异或校验值 */
    uint8_t payload[PROTO_MAX_PAYLOAD];  /* 负载数据缓存 */
} ProtoParser_t;

/* 初始化协议帧解析器 */
void Protocol_ParserInit(ProtoParser_t *parser);

/* 向状态机输入单个接收字节，校验通过并解析出完整帧时返回 true */
bool Protocol_ParserFeed(ProtoParser_t *parser, uint8_t byte);

/* 打包协议帧 [0xAA, 0x55, cmd, len, payload..., xor_sum]，返回帧总长度，参数非法返回 0 */
uint16_t Protocol_BuildFrame(uint8_t cmd,
                             const uint8_t *payload,
                             uint8_t len,
                             uint8_t *out_buf);

#endif
