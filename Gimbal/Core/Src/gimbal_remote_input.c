/**
 * @file gimbal_remote_input.c
 * @brief 从 USART1 按字节接收 SBUS，并复制完整的遥控快照。
 * @board 云台板
 * @vehicle_function 接收遥控帧，统一判断遥控在线和 SD 使能状态。
 * @inputs USART1 单字节中断、HAL 毫秒计数。
 * @outputs 原始通道、失控标志、有效帧计数和本机接收时间。
 * @dependencies gimbal_remote_input.h、HAL UART、CMSIS 中断屏蔽接口。
 * @note 中断更新原始通道，主循环在临界区复制整帧。
 */
#include "gimbal_remote_input.h"

#include <string.h>

#define SBUS_HEADER_BYTE 0x0FU
#define SBUS_TIMEOUT_MS 100U
#define SD_ENABLE_THRESHOLD 1400U

static uint8_t received_byte;
static uint8_t frame_buffer[RC_SBUS_FRAME_LENGTH];
static uint8_t buffered_byte_count;

// 这些变量保留原有链接名，便于继续使用已有的调试观察项。
volatile uint16_t rc_ch[RC_SBUS_CHANNEL_COUNT];
volatile uint32_t rc_last_ms;
volatile uint32_t rc_cnt; // 已通过帧头和帧尾检查的 SBUS 帧数
volatile uint8_t rc_ok;
volatile uint8_t rc_failsafe = 1;

void RC_SBUS_Start(UART_HandleTypeDef *huart) // 项目函数，在 USART1 上启动单字节中断接收
{
    if (huart == 0 || huart->Instance != USART1)
        return;
    buffered_byte_count = 0;
    rc_ok = 0;
    rc_failsafe = 1;
    HAL_UART_Receive_IT(huart, &received_byte, 1); // HAL 库，安排下一次单字节接收
}

static void decode_sbus_frame(void) // 项目函数，从已对齐的 25 字节帧中读出通道和接收状态
{
    for (uint8_t channel_index = 0; channel_index < RC_SBUS_CHANNEL_COUNT; ++channel_index)
    {
        uint32_t channel_start_bit = (uint32_t)channel_index * 11U;
        uint32_t byte_index = 1U + (channel_start_bit >> 3); // SBUS 字节 0 是帧头，通道位流从字节 1 开始
        uint32_t bit_offset = channel_start_bit & 7U;
        uint32_t channel_window = (uint32_t)frame_buffer[byte_index] |
                                  ((uint32_t)frame_buffer[byte_index + 1] << 8) |
                                  ((uint32_t)frame_buffer[byte_index + 2] << 16);
        rc_ch[channel_index] = (uint16_t)((channel_window >> bit_offset) & 0x07FFU); // 每路 11 位，通道数据按低位优先排列
    }
    rc_failsafe = (uint8_t)((frame_buffer[23] & 0x0CU) != 0U); // SBUS 状态字节的 bit2 为丢帧，bit3 为失控
    rc_ok = 1;                                                 // 帧格式正确，遥控是否可用还取决于状态位与接收时间
    rc_last_ms = HAL_GetTick();                                // HAL 库，读取本板的毫秒计数
    rc_cnt++;
}

void RC_SBUS_ReadByte(UART_HandleTypeDef *huart) // 项目函数，收齐一帧后解码，并安排下一个字节的中断接收
{
    if (huart == 0 || huart->Instance != USART1)
        return;
    if (buffered_byte_count != 0U || received_byte == SBUS_HEADER_BYTE)
        frame_buffer[buffered_byte_count++] = received_byte;

    if (buffered_byte_count == RC_SBUS_FRAME_LENGTH)
    {
        if ((frame_buffer[RC_SBUS_FRAME_LENGTH - 1U] & 0x0FU) == 0U)
        {
            decode_sbus_frame();
            buffered_byte_count = 0U;
        }
        else
        {
            // 帧尾不匹配时保留从下一个候选帧头开始的数据，避免丢掉已经收到的半帧。
            uint8_t *next_header = memchr(frame_buffer + 1U, SBUS_HEADER_BYTE, RC_SBUS_FRAME_LENGTH - 1U);
            buffered_byte_count = next_header ? (uint8_t)(frame_buffer + RC_SBUS_FRAME_LENGTH - next_header) : 0U;
            if (next_header)
                memmove(frame_buffer, next_header, buffered_byte_count);
        }
    }
    HAL_UART_Receive_IT(huart, &received_byte, 1); // HAL 库，安排下一次单字节接收
}

void RC_SBUS_CopyData(RC_SBUS_Snapshot *snapshot) // 项目函数，在临界区复制接收机通道、状态和本机时间戳
{
    if (snapshot == 0)
        return;
    uint32_t saved_primask = __get_PRIMASK(); // CMSIS 内核接口，保存当前中断屏蔽状态
    __disable_irq();                          // CMSIS 内核接口，暂时屏蔽可屏蔽中断
    for (uint8_t channel_index = 0; channel_index < RC_SBUS_CHANNEL_COUNT; ++channel_index)
        snapshot->channels[channel_index] = rc_ch[channel_index];
    snapshot->last_frame_ms = rc_last_ms;
    snapshot->frame_count = rc_cnt;
    snapshot->valid = rc_ok;
    snapshot->failsafe = rc_failsafe;
    __set_PRIMASK(saved_primask); // CMSIS 内核接口，恢复进入临界区前的中断状态
}

bool gimbal_remote_is_online(const RC_SBUS_Snapshot *remote, uint32_t now_ms)
{
    return remote->valid && !remote->failsafe && now_ms - remote->last_frame_ms <= SBUS_TIMEOUT_MS;
}

bool gimbal_remote_is_enabled(const RC_SBUS_Snapshot *remote, uint32_t now_ms)
{
    return gimbal_remote_is_online(remote, now_ms) && remote->channels[REMOTE_SD] > SD_ENABLE_THRESHOLD;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) // HAL 回调，项目实现；把收到的一个字节交给 SBUS 解析器
{
    RC_SBUS_ReadByte(huart); // 项目函数，拼接 25 字节 SBUS 帧，解码通道后续收一个字节
}
