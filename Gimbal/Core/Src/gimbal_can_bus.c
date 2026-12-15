/**
 * @file gimbal_can_bus.c
 * @brief CAN1 连接 Pitch、Yaw 和底盘，CAN2 控制 M2006。
 * @board 云台板
 * @vehicle_function 在云台板收发三个电机的数据，并与底盘交换遥控和角速度。
 * @inputs CAN 接收帧、电机给定和遥控快照。
 * @outputs 电机遥测、电压和电流命令、底盘遥控数据帧。
 * @dependencies can.h、main.h、STM32F4 HAL bxCAN。
 * @note FIFO0 中断写入电机反馈，主循环复制反馈并提交发送请求。
 */
#include "gimbal_can_bus.h"
#include "motor2006.h"

#include "can.h"
#include "main.h"

#define PITCH_FEEDBACK_ID    0x209U
#define YAW_FEEDBACK_ID      0x20AU
#define GM6020_COMMAND_ID    0x2FFU  // CAN1 上 5 号 Pitch 和 6 号 Yaw 共用一帧
#define CHASSIS_GYRO_ID      0x303U
#define CHASSIS_REMOTE_ID    0x301U
#define CHASSIS_REMOTE_PERIOD_MS 10U
#define CAN2_FIRST_FILTER_BANK 14U

volatile PitchMotorFeedback pitch_motor_feedback;
static volatile YawFeedback yaw_feedback;
volatile int16_t pitch_can_voltage;  // 最近成功写入 CAN 发送邮箱的电压给定

static HAL_StatusTypeDef configure_rx_filter(CAN_HandleTypeDef *hcan,
                                             uint32_t bank, uint32_t std_id)
{
    const uint32_t id_high = std_id << 5U;
    CAN_FilterTypeDef filter = {
        .FilterBank = bank,
        .SlaveStartFilterBank = CAN2_FIRST_FILTER_BANK,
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
    if (configure_rx_filter(&hcan1, 0U, PITCH_FEEDBACK_ID) != HAL_OK ||
        configure_rx_filter(&hcan1, 1U, YAW_FEEDBACK_ID) != HAL_OK ||
        configure_rx_filter(&hcan1, 2U, CHASSIS_GYRO_ID) != HAL_OK ||
        configure_rx_filter(&hcan1, 3U, MOTOR2006_FEEDBACK_ID) != HAL_OK ||  // 只统计，便于排查封装线束
        configure_rx_filter(&hcan2, CAN2_FIRST_FILTER_BANK, MOTOR2006_FEEDBACK_ID) != HAL_OK ||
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

    if (hcan->Instance != CAN1 && hcan->Instance != CAN2) return;
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, payload) != HAL_OK) return;
    if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA) return;
    if (hcan->Instance == CAN2)
    {
        if (rx_header.StdId == MOTOR2006_FEEDBACK_ID && rx_header.DLC == 8U)
            Motor2006_ReadFeedback(payload);
        return;
    }
    if (rx_header.StdId == CHASSIS_GYRO_ID && rx_header.DLC == 2U)
    {
        const int16_t raw = (int16_t)(((uint16_t)payload[0] << 8) | payload[1]);
        yaw_feedback.chassis_rpm = (float)raw * 0.02f;
        yaw_feedback.gyro_ms = HAL_GetTick();
        yaw_feedback.gyro_received = true;
        return;
    }
    if (rx_header.DLC != 8U) return;

    if (rx_header.StdId == YAW_FEEDBACK_ID)
    {
        const uint16_t encoder = ((uint16_t)payload[0] << 8) | payload[1];
        if (encoder >= 8192U) return;
        yaw_feedback.encoder = encoder;
        yaw_feedback.rpm = (int16_t)(((uint16_t)payload[2] << 8) | payload[3]);
        yaw_feedback.motor_ms = HAL_GetTick();
        yaw_feedback.motor_received = true;
        return;
    }

    if (rx_header.StdId == MOTOR2006_FEEDBACK_ID)
    {
        Motor2006_CountCAN1Frame();
        return;
    }

    if (rx_header.StdId != PITCH_FEEDBACK_ID) return;

    pitch_motor_feedback.encoder = (uint16_t)(((uint16_t)payload[0] << 8) | payload[1]);
    pitch_motor_feedback.rpm = (int16_t)(((uint16_t)payload[2] << 8) | payload[3]);
    pitch_motor_feedback.torque_current_raw = (int16_t)(((uint16_t)payload[4] << 8) | payload[5]);
    pitch_motor_feedback.received_ms = HAL_GetTick();
    pitch_motor_feedback.frame_count++;
    pitch_motor_feedback.received = true;
}

void gimbal_can_read_yaw(YawFeedback *feedback)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *feedback = yaw_feedback;
    __set_PRIMASK(primask);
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

// 同一控制周期只提交一次 0x2FF，避免单轴报文把另一轴的给定清零。
bool gimbal_can_send_axis_voltages(int16_t pitch_voltage, int16_t yaw_voltage)
{
    static uint32_t last_mailbox;
    const uint16_t pitch = (uint16_t)pitch_voltage;
    const uint16_t yaw = (uint16_t)yaw_voltage;
    uint8_t payload[8] = {
        (uint8_t)(pitch >> 8), (uint8_t)pitch,  // D0、D1：5 号 Pitch
        (uint8_t)(yaw >> 8), (uint8_t)yaw,      // D2、D3：6 号 Yaw，其余字节自动补零
    };

    if (!send_can_frame(&hcan1, GM6020_COMMAND_ID, payload, &last_mailbox)) return false;
    pitch_can_voltage = pitch_voltage;
    return true;
}

// 发送m2006电流
bool gimbal_can_send_motor2006_current(int16_t current)
{
    static uint32_t last_mailbox;
    const uint16_t raw = (uint16_t)current;
    uint8_t payload[8] = {[4] = (uint8_t)(raw >> 8), [5] = (uint8_t)raw};
    return send_can_frame(&hcan2, MOTOR2006_COMMAND_ID, payload, &last_mailbox);
}

//发送遥控给底盘
bool gimbal_can_forward_remote(const RC_SBUS_Snapshot *remote, uint32_t now_ms, bool yaw_ready)
{
    static uint32_t last_attempt_ms;//上次发送时间
    static uint32_t last_mailbox;//上次发送邮箱
    if (now_ms - last_attempt_ms < CHASSIS_REMOTE_PERIOD_MS) return false;
    last_attempt_ms = now_ms;

    // 与底盘约定的通道顺序，每路 11 位，共 55 位，低字节先发。
    static const uint8_t channels[] = {REMOTE_YAW, REMOTE_FORWARD, REMOTE_STRAFE, REMOTE_SC, REMOTE_SD};
    uint64_t packed = 0;//打包后的遥控通道
    for (unsigned i = 0; i < sizeof(channels); ++i)
        packed |= (uint64_t)(remote->channels[channels[i]] & 0x7FFU) << (11U * i);

    uint8_t payload[8];
    for (unsigned i = 0; i < 7U; ++i) payload[i] = (uint8_t)(packed >> (8U * i));
    // D7 bit0 仍表示遥控在线。bit1 置位时，底盘等待稳向反馈就绪再跟随或自旋。
    payload[7] = gimbal_remote_is_online(remote, now_ms);
    if (!yaw_ready) payload[7] |= 0x02U;
    return send_can_frame(&hcan1, CHASSIS_REMOTE_ID, payload, &last_mailbox);
}
