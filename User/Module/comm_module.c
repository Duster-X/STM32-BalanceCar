/**
 * @file    comm_module.c
 * @brief   蓝牙串口通信与上位机协议收发解析模块实现
 */
#include "comm_module.h"

#include "bsp_time.h"
#include "bt_device.h"
#include "chassis_module.h"
#include "component_protocol.h"
#include "imu_module.h"

#include <stddef.h>
#include <string.h>

#define COMM_TELEMETRY_PERIOD_MS  50U
#define COMM_LINK_TIMEOUT_MS      1500U
#define COMM_DRIVE_TIMEOUT_MS     600U
#define COMM_MAX_RX_PER_CALL      32U

static ProtoParser_t s_parser;
static CommStatus_t s_status;
/* 默认 PID 与机械零点参数 */
static CommPidParams_t s_pid =
{
    250.0f, /* 直立环 Kp */
    15.0f,  /* 直立环 Kd */
    250.0f, /* 速度环 Kp */
    0.6f,  /* 速度环 Ki */
    200.0f,  /* 转向环 Kp */
    5.00f,  /* 转向环 Kd */
    1.00f   /* 机械零点倾角 */
};

static uint32_t s_last_rx_ms = 0U;
static uint32_t s_last_drive_ms = 0U;
static uint32_t s_last_tx_ms = 0U;
static CommBalCmd_t s_pending_bal_cmd = COMM_BAL_CMD_NONE;

static int16_t CommModule_ReadI16LE(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static void CommModule_WriteI16LE(uint8_t *p, int16_t v)
{
    uint16_t uv = (uint16_t)v;
    p[0] = (uint8_t)(uv & 0xFFU);
    p[1] = (uint8_t)((uv >> 8U) & 0xFFU);
}

static void CommModule_SendPidAck(void)
{
    uint8_t payload[28];
    uint8_t frame[PROTO_MAX_FRAME];
    uint16_t flen;

    memcpy(&payload[0],  &s_pid.bal_kp,        4U);
    memcpy(&payload[4],  &s_pid.bal_kd,        4U);
    memcpy(&payload[8],  &s_pid.vel_kp,        4U);
    memcpy(&payload[12], &s_pid.vel_ki,        4U);
    memcpy(&payload[16], &s_pid.turn_kp,       4U);
    memcpy(&payload[20], &s_pid.turn_kd,       4U);
    memcpy(&payload[24], &s_pid.mech_zero_deg, 4U);

    flen = Protocol_BuildFrame(COMM_RSP_PID, payload, 28U, frame);
    if (flen > 0U)
    {
        (void)BtDevice_Send(frame, flen);
        ++s_status.tx_frames;
    }
}

/* 打包并发送 28 字节实时遥测帧（姿态、编码器、PWM、IMU 状态及原始六轴） */
static void CommModule_SendTelemetry(void)
{
    ImuData_t imu;
    ChassisStatus_t ch;
    uint8_t payload[28];
    uint8_t frame[PROTO_MAX_FRAME];
    uint16_t flen;

    ImuModule_GetData(&imu);
    ChassisModule_GetStatus(&ch);

    CommModule_WriteI16LE(&payload[0],  (int16_t)(imu.pitch_deg * 100.0f));
    CommModule_WriteI16LE(&payload[2],  (int16_t)(imu.pitch_rate_dps * 10.0f));
    CommModule_WriteI16LE(&payload[4],  (int16_t)(imu.yaw_rate_dps * 10.0f));
    CommModule_WriteI16LE(&payload[6],  ch.enc_delta_left);
    CommModule_WriteI16LE(&payload[8],  ch.enc_delta_right);
    CommModule_WriteI16LE(&payload[10], ch.pwm_left);
    CommModule_WriteI16LE(&payload[12], ch.pwm_right);
    payload[14] = (uint8_t)imu.state;
    payload[15] = (uint8_t)imu.axis;
    CommModule_WriteI16LE(&payload[16], imu.raw_ax);
    CommModule_WriteI16LE(&payload[18], imu.raw_ay);
    CommModule_WriteI16LE(&payload[20], imu.raw_az);
    CommModule_WriteI16LE(&payload[22], imu.raw_gx);
    CommModule_WriteI16LE(&payload[24], imu.raw_gy);
    CommModule_WriteI16LE(&payload[26], imu.raw_gz);

    flen = Protocol_BuildFrame(COMM_RSP_TELEMETRY, payload, 28U, frame);
    if (flen > 0U)
    {
        (void)BtDevice_Send(frame, flen);
        ++s_status.tx_frames;
    }
}

/* 解析并执行单帧蓝牙下行指令 */
static void CommModule_HandleFrame(uint32_t now_ms)
{
    ++s_status.rx_frames;
    s_last_rx_ms = now_ms;
    s_status.link_active = true;

    switch (s_parser.cmd)
    {
        case COMM_CMD_HEARTBEAT:
            break;

        case COMM_CMD_DRIVE:
            if (s_parser.len >= 4U)
            {
                s_status.remote_speed = CommModule_ReadI16LE(&s_parser.payload[0]);
                s_status.remote_turn = CommModule_ReadI16LE(&s_parser.payload[2]);
                s_last_drive_ms = now_ms;
            }
            break;

        case COMM_CMD_CAR_CTRL:
            if (s_parser.len >= 1U)
            {
                uint8_t act = s_parser.payload[0];
                if (act == COMM_ACT_STOP)
                {
                    s_status.remote_speed = 0;
                    s_status.remote_turn = 0;
                    s_pending_bal_cmd = COMM_BAL_CMD_STOP;
                    ChassisModule_Stop();
                }
                else if (act == COMM_ACT_START_BAL)
                {
                    s_pending_bal_cmd = COMM_BAL_CMD_START;
                }
                else if (act == COMM_ACT_CALIB_IMU)
                {
                    ImuModule_StartCalibration();
                }
                else if (act == COMM_ACT_ZERO_ENC)
                {
                    ChassisModule_StopAndZero();
                }
                else if (act == COMM_ACT_TOGGLE_AXIS)
                {
                    ImuModule_TogglePitchAxis();
                }
            }
            break;

        case COMM_CMD_SET_PID:
            if (s_parser.len >= 28U)
            {
                memcpy(&s_pid.bal_kp,        &s_parser.payload[0],  4U);
                memcpy(&s_pid.bal_kd,        &s_parser.payload[4],  4U);
                memcpy(&s_pid.vel_kp,        &s_parser.payload[8],  4U);
                memcpy(&s_pid.vel_ki,        &s_parser.payload[12], 4U);
                memcpy(&s_pid.turn_kp,       &s_parser.payload[16], 4U);
                memcpy(&s_pid.turn_kd,       &s_parser.payload[20], 4U);
                memcpy(&s_pid.mech_zero_deg, &s_parser.payload[24], 4U);
                CommModule_SendPidAck();
            }
            break;

        case COMM_CMD_GET_PID:
            CommModule_SendPidAck();
            break;

        default:
            break;
    }
}

void CommModule_Init(void)
{
    uint32_t now_ms = BSP_TimeGetMs();

    Protocol_ParserInit(&s_parser);
    s_status.link_active = false;
    s_status.remote_speed = 0;
    s_status.remote_turn = 0;
    s_status.rx_frames = 0U;
    s_status.tx_frames = 0U;

    s_last_rx_ms = now_ms - COMM_LINK_TIMEOUT_MS;
    s_last_drive_ms = now_ms;
    s_last_tx_ms = now_ms;
}

/* 5ms 周期处理串口指令接收解析与定时遥测上报 */
void CommModule_Process(void)
{
    uint32_t now_ms = BSP_TimeGetMs();
    uint8_t byte;
    uint8_t count = 0U;

    /* 限次读取接收字节并喂入协议解析器 */
    while ((count < COMM_MAX_RX_PER_CALL) && BtDevice_ReadByte(&byte))
    {
        ++count;
        if (Protocol_ParserFeed(&s_parser, byte))
        {
            CommModule_HandleFrame(now_ms);
        }
    }

    /* 通信链路超时保护：断开时清除遥控并停止电机 */
    if (s_status.link_active && ((uint32_t)(now_ms - s_last_rx_ms) >= COMM_LINK_TIMEOUT_MS))
    {
        s_status.link_active = false;
        s_status.remote_speed = 0;
        s_status.remote_turn = 0;
        ChassisModule_Stop();
    }

    /* 遥控指令超时保护：无新指令时归零速度与转向 */
    if ((uint32_t)(now_ms - s_last_drive_ms) >= COMM_DRIVE_TIMEOUT_MS)
    {
        s_status.remote_speed = 0;
        s_status.remote_turn = 0;
    }

    /* 按 20Hz 周期上报遥测数据 */
    if ((uint32_t)(now_ms - s_last_tx_ms) >= COMM_TELEMETRY_PERIOD_MS)
    {
        s_last_tx_ms = now_ms;
        CommModule_SendTelemetry();
    }
}

void CommModule_GetStatus(CommStatus_t *out_status)
{
    if (out_status == NULL)
    {
        return;
    }
    *out_status = s_status;
}

CommBalCmd_t CommModule_ConsumeBalanceCmd(void)
{
    CommBalCmd_t cmd = s_pending_bal_cmd;
    s_pending_bal_cmd = COMM_BAL_CMD_NONE;
    return cmd;
}

void CommModule_GetPidParams(CommPidParams_t *out_pid)
{
    if (out_pid == NULL)
    {
        return;
    }
    *out_pid = s_pid;
}
