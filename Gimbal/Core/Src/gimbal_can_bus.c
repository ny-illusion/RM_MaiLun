/**
 * @file gimbal_can_bus.c
 * @brief 管理 CAN1 上的俯仰反馈、俯仰电压命令和底盘遥控转发。
 * @board 云台板
 * @vehicle_function 接收 0x209，发送 0x2FF 和 0x301。
 * @inputs CAN1 FIFO0 反馈帧、俯仰电压给定和遥控快照。
 * @outputs 电机遥测、电压命令和底盘遥控数据帧。
 * @dependencies can.h、main.h、STM32F4 HAL bxCAN。
 * @note FIFO0 中断写入电机反馈，主循环复制反馈并提交发送请求。
 */
#include "gimbal_can_bus.h"
#include "motor2006.h"

#include "can.h"
#include "main.h"

#define PITCH_FEEDBACK_ID    0x209U//俯仰电机反馈id
#define PITCH_COMMAND_ID     0x2FFU//俯仰电机命令报文
#define CHASSIS_REMOTE_ID    0x301U//底盘遥控数据帧id
#define CHASSIS_REMOTE_PERIOD_MS 10U//底盘遥控数据帧发送周期

volatile PitchMotorFeedback pitch_motor_feedback;
volatile int16_t pitch_can_voltage;  // 最近成功写入 CAN 发送邮箱的电压给定

static HAL_StatusTypeDef configure_rx_filter(CAN_HandleTypeDef *hcan,
                                             uint32_t bank, uint32_t std_id)
{
    const uint32_t id_high = std_id << 5U;
    CAN_FilterTypeDef filter = {
        .FilterBank = bank,
        .SlaveStartFilterBank = 14U,//分界线
        .FilterMode = CAN_FILTERMODE_IDLIST,
        .FilterScale = CAN_FILTERSCALE_32BIT,
        .FilterIdHigh = id_high,
        .FilterIdLow = 0U,
        .FilterMaskIdHigh = id_high,
        .FilterMaskIdLow = 0U,
        .FilterFIFOAssignment = CAN_FILTER_FIFO0,
        .FilterActivation = CAN_FILTER_ENABLE,
    };

    return HAL_CAN_ConfigFilter(hcan, &filter);
}

void gimbal_can_start(void)
{
    if (configure_rx_filter(&hcan1, 0U, MOTOR2006_FEEDBACK_ID) != HAL_OK ||
        configure_rx_filter(&hcan2, 14U, PITCH_FEEDBACK_ID) != HAL_OK ||
        HAL_CAN_Start(&hcan1) != HAL_OK ||
        HAL_CAN_Start(&hcan2) != HAL_OK ||
        HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK ||
        HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        Error_Handler();
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)//can回调
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t payload[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, payload) != HAL_OK) return;
    if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA || rx_header.DLC != 8U) return;

    if (hcan->Instance == CAN1 && rx_header.StdId == MOTOR2006_FEEDBACK_ID)
    {
        Motor2006_ReadFeedback(payload);
        return;
    }

    if (hcan->Instance != CAN2 || rx_header.StdId != PITCH_FEEDBACK_ID) return;

    pitch_motor_feedback.encoder = (uint16_t)(((uint16_t)payload[0] << 8) | payload[1]);
    pitch_motor_feedback.rpm = (int16_t)(((uint16_t)payload[2] << 8) | payload[3]);
    pitch_motor_feedback.torque_current_raw = (int16_t)(((uint16_t)payload[4] << 8) | payload[5]);
    pitch_motor_feedback.received_ms = HAL_GetTick();
    pitch_motor_feedback.frame_count++;
    pitch_motor_feedback.received = true;
}

bool gimbal_can_read_pitch(PitchMotorFeedback *feedback)  // 项目函数，在临界区复制整帧反馈及接收状态
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *feedback = pitch_motor_feedback;
    __set_PRIMASK(primask);  // CMSIS 内核接口，恢复调用前的中断屏蔽状态
    return feedback->received;
}

static bool send_can_frame(CAN_HandleTypeDef *hcan, uint32_t id,
                           uint8_t payload[8], uint32_t *last_mailbox)
{
    if (*last_mailbox != 0U &&
        HAL_CAN_IsTxMessagePending(hcan, *last_mailbox) &&
        (hcan->Instance->sTxMailBox[POSITION_VAL(*last_mailbox)].TIR >> 21) == id)
    {
        HAL_CAN_AbortTxRequest(hcan, *last_mailbox);
        return false;
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U) return false;

    CAN_TxHeaderTypeDef header = {
        .StdId = id,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = 8U,
    };
    uint32_t mailbox;
    if (HAL_CAN_AddTxMessage(hcan, &header, payload, &mailbox) != HAL_OK) return false;

    *last_mailbox = mailbox;
    return true;
}

void gimbal_can_send_pitch_voltage(int16_t voltage)
{
    static uint32_t last_mailbox;
    const uint16_t raw = (uint16_t)voltage;
    uint8_t payload[8] = {(uint8_t)(raw >> 8), (uint8_t)raw};  // 5 号电机占前两字节，高字节在前
    if (send_can_frame(&hcan2, PITCH_COMMAND_ID, payload, &last_mailbox)) pitch_can_voltage = voltage;
}

void gimbal_can_forward_remote(const RC_SBUS_Snapshot *remote, uint32_t now_ms)
{
    static uint32_t last_attempt_ms;//上次发送时间
    static uint32_t last_mailbox;//上次发送邮箱
    if (now_ms - last_attempt_ms < CHASSIS_REMOTE_PERIOD_MS) return;
    last_attempt_ms = now_ms;

    // 与底盘约定的通道顺序，每路 11 位，共 55 位，低字节先发。
    static const uint8_t channels[] = {REMOTE_YAW, REMOTE_FORWARD, REMOTE_STRAFE, REMOTE_SC, REMOTE_SD};
    uint64_t packed = 0;//打包后的遥控通道
    for (unsigned i = 0; i < sizeof(channels); ++i)
        packed |= (uint64_t)(remote->channels[channels[i]] & 0x7FFU) << (11U * i);

    uint8_t payload[8];
    for (unsigned i = 0; i < 7U; ++i) payload[i] = (uint8_t)(packed >> (8U * i));
    payload[7] = gimbal_remote_is_online(remote, now_ms);  // 底盘独立读取 SD，末字节只标记链路有效
    send_can_frame(&hcan1, CHASSIS_REMOTE_ID, payload, &last_mailbox);

    // 0x302 只传给底盘，由底盘统一发送电机组帧 0x1FF。
    static uint32_t motor2006_mailbox;
    const uint16_t bits = (uint16_t)Motor2006_Current(remote);
    uint8_t request[8] = {(uint8_t)(bits >> 8), (uint8_t)bits};//m2006电机请求电流
    send_can_frame(&hcan1, MOTOR2006_RELAY_ID, request, &motor2006_mailbox);
}
