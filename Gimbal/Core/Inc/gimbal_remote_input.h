/**
 * @file gimbal_remote_input.h
 * @brief 声明 SBUS 帧和通道数量、遥控快照以及接收接口。
 * @board 云台板
 * @vehicle_function 给俯仰、摩擦轮、指示灯和底盘转发提供同一帧遥控输入。
 * @inputs USART1 句柄或待填充的快照地址。
 * @outputs RC_SBUS_Snapshot 及原有 RC_SBUS_* 接口。
 * @dependencies main.h 提供的 HAL 类型、gimbal_remote_input.c。
 * @note SBUS 数组下标从 0 开始，CH2 为下标 1，SD 为下标 5。
 */
#ifndef GIMBAL_REMOTE_INPUT_H
#define GIMBAL_REMOTE_INPUT_H

#include <stdbool.h>
#include "main.h"

#define SBUS_FRAME_LENGTH 25U
#define SBUS_CHANNEL_COUNT 16U

// 本车使用的 SBUS 下标。底盘 CAN 帧按 yaw、前后、横移、SC、SD 的顺序取值。
enum
{
    REMOTE_YAW = 0,
    REMOTE_PITCH = 1,
    REMOTE_FORWARD = 2, // 前后
    REMOTE_STRAFE = 3,  // 左右
    REMOTE_SC = 4,      // 自旋
    REMOTE_SD = 5,      // 总使能
    REMOTE_SA = 6       // CH7，M2006 运行开关
};

typedef struct
{
    uint16_t channels[SBUS_CHANNEL_COUNT]; // 下标 0 对应 CH1，每路原始值占 11 位
    uint32_t last_frame_ms;                // 生成该快照的板子最近收到帧的时间，单位 ms
    uint32_t frame_count;                  // 已接收的格式正确的帧数，包括遥控标记失控的帧
    uint8_t valid;                         // 已经收到格式正确的帧，仍需结合 failsafe 与帧龄判断
    uint8_t failsafe;                      // 源遥控丢帧、失控或被发送端判为过期
} RC_SBUS_Snapshot;

// 与底盘的 SC2 档位边界一致。无效开关值不得开启高速自旋滤波。
static inline bool gimbal_remote_high_spin(const RC_SBUS_Snapshot *remote)
{
    const uint16_t sc = remote->channels[REMOTE_SC];
    return sc > 1358U && sc <= 1748U;
}

bool gimbal_remote_is_online(const RC_SBUS_Snapshot *remote, uint32_t now_ms);  // 项目函数，检查帧状态和接收时间
bool gimbal_remote_is_enabled(const RC_SBUS_Snapshot *remote, uint32_t now_ms); // 项目函数，遥控在线且 SD 拨上时使能

void RC_SBUS_Start(UART_HandleTypeDef *huart);     // 项目函数，在 USART1 上启动单字节中断接收
void RC_SBUS_ReadByte(UART_HandleTypeDef *huart);  // 项目函数，拼接 25 字节 SBUS 帧，解码通道后续收一个字节
void RC_SBUS_CopyData(RC_SBUS_Snapshot *snapshot); // 项目函数，在临界区复制接收机通道、状态和本机时间戳
#endif
