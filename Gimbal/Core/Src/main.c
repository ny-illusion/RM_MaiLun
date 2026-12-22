/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file main.c
  * @brief 初始化云台板，转发遥控数据并更新双轴云台、M2006 和摩擦轮。
  * @board 云台板
  * @vehicle_function 启动遥控输入、双轮 PWM 和 IMU 对地调平，并向底盘转发遥控通道。
  * @inputs 复位入口、外部时钟和各外设初始化结果。
  * @outputs 系统时钟、运行中的接收中断和主循环。
  * @dependencies STM32F4 HAL、CubeMX 外设初始化、SBUS 接收、CAN 转发、摩擦轮控制、BMI088 姿态采样和俯仰控制。
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "gimbal_remote_input.h"
#include "gimbal_can_bus.h"
#include "gimbal_attitude.h"
#include "gimbal_pitch_control.h"
#include "gimbal_yaw_control.h"
#include "motor2006.h"
#include "gimbal_friction_wheels.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
    bool valid;
    uint16_t encoder;
    int16_t voltage;
    int16_t rpm;
    int16_t current_raw;
} PitchFollowSample;

typedef struct
{
    uint32_t samples;
    uint32_t accel_rejected;
    uint32_t control_inactive;
    uint32_t can_send_failed;
    uint16_t max_encoder;
    float target_deg;
    float pitch_deg;
    int16_t voltage;
    int16_t rpm;
    int16_t current_raw;
    float pitch_rate_dps;
    PitchFollowSample follow;     // 进入高档前的水平保持读数
    uint32_t limit_samples;       // 持续负限幅且转速接近零的采样次数
    float limit_current_avg;      // 这些采样的有符号转矩电流原始值均值
} PitchSpinDebug;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SPIN_SC_THRESHOLD 1358U  // newchassis 的 SC_ON，中档仍然跟随
#define SPIN_MIN_RPM 10.0f       // 确认底盘已转动，排除静止时的零偏
#define SPIN_GYRO_TIMEOUT_MS 20U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// Live Watch 查看上一次自旋。退出高档后保留统计和最靠后时的读数。
static volatile PitchSpinDebug pitch_spin_debug;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static bool chassis_is_spinning(const RC_SBUS_Snapshot *remote)
{
    YawFeedback yaw;
    gimbal_can_read_yaw(&yaw);
    const uint32_t now_ms = HAL_GetTick();
    return gimbal_remote_is_enabled(remote, now_ms) && yaw.gyro_received &&
           now_ms - yaw.gyro_ms <= SPIN_GYRO_TIMEOUT_MS &&
           (yaw.chassis_rpm >= SPIN_MIN_RPM || yaw.chassis_rpm <= -SPIN_MIN_RPM);
}

static void record_pitch_spin(bool high_gear, bool spinning, int16_t voltage, bool sent)
{
    // 同一高档期间即使反馈短暂中断，也不清空已经记录的异常。
    static bool recording;
    static PitchFollowSample follow;
    static uint32_t limit_since_ms;
    static bool at_limit;
    const bool slow = pitch_control_rpm >= -2 && pitch_control_rpm <= 2;
    const bool negative_limit = spinning && sent && pitch_control_enabled &&
                                voltage == -(int16_t)PITCH_VOLTAGE_LIMIT;
    if (!negative_limit) at_limit = false;
    if (!high_gear)
    {
        recording = false;
        follow = (PitchFollowSample){0};
        if (pitch_control_enabled && sent && slow && pitch_target_deg == 0.0f &&
            gimbal_attitude.pitch_deg >= -2.0f && gimbal_attitude.pitch_deg <= 2.0f)
        {
            follow = (PitchFollowSample){
                .valid = true, .encoder = pitch_control_encoder, .voltage = voltage,
                .rpm = pitch_control_rpm, .current_raw = pitch_control_current_raw,
            };
        }
    }
    if (!spinning) return;
    if (!recording)
    {
        pitch_spin_debug = (PitchSpinDebug){.follow = follow};
        recording = true;
    }

    ++pitch_spin_debug.samples;
    if (gimbal_attitude.accel_rejected) ++pitch_spin_debug.accel_rejected;
    if (!sent) ++pitch_spin_debug.can_send_failed;
    if (!pitch_control_enabled)
    {
        ++pitch_spin_debug.control_inactive;
        return;
    }
    const uint16_t encoder = pitch_control_encoder;
    if (encoder >= pitch_spin_debug.max_encoder)
    {
        pitch_spin_debug.max_encoder = encoder;
        pitch_spin_debug.target_deg = pitch_target_deg;
        pitch_spin_debug.pitch_deg = gimbal_attitude.pitch_deg;
        pitch_spin_debug.voltage = voltage;
        pitch_spin_debug.rpm = pitch_control_rpm;
        pitch_spin_debug.current_raw = pitch_control_current_raw;
        pitch_spin_debug.pitch_rate_dps = gimbal_attitude.pitch_rate_dps;
    }

    // 反馈先于本轮命令。等负限幅持续超过反馈有效期，再统计近静止时的电流。
    if (negative_limit)
    {
        if (!at_limit) limit_since_ms = gimbal_attitude.sample_ms;
        at_limit = true;
        if (slow && gimbal_attitude.sample_ms - limit_since_ms > 20U)
        {
            ++pitch_spin_debug.limit_samples;
            pitch_spin_debug.limit_current_avg +=
                (pitch_control_current_raw - pitch_spin_debug.limit_current_avg) / pitch_spin_debug.limit_samples;
        }
    }
}

static void update_sd_leds(bool enabled)  // 项目函数，根据本周期的 SD 总使能更新红绿灯
{
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);  // PH11 绿灯，使能时亮
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, enabled ? GPIO_PIN_RESET : GPIO_PIN_SET);  // PH12 红灯，未使能或失联时亮
}

static void update_gimbal(void)  // 项目函数，每毫秒最多复制一次遥控快照，各模块按自己的周期运行
{
    static uint32_t last_update_ms;
    static uint32_t last_sample_ms;
    if (HAL_GetTick() == last_update_ms) return;
    RC_SBUS_Snapshot remote;
    RC_SBUS_CopyData(&remote);  // 中断负责收帧，本次循环的各模块共用这一份通道数据
    last_update_ms = HAL_GetTick();  // 在复制后取时间，避免快照时间戳比本次调度时间更新
    // 每 5 ms 采样一次，两轴共用本轮姿态和实际时间间隔。SD 关闭时也持续校零、采样。
    const uint32_t elapsed_ms = last_update_ms - last_sample_ms;
    if (elapsed_ms >= GIMBAL_IMU_PERIOD_MS)
    {
        last_sample_ms = last_update_ms;
        const uint16_t sc = remote.channels[REMOTE_SC];
        const bool high_gear = sc > SPIN_SC_THRESHOLD && sc <= 1748U;
        const bool spinning = high_gear && chassis_is_spinning(&remote);
        gimbal_attitude_update(last_sample_ms, elapsed_ms, spinning);
        const int16_t pitch_voltage = gimbal_pitch_control_update(&remote, elapsed_ms);
        const int16_t yaw_voltage = gimbal_yaw_control_update(&remote, elapsed_ms);
        const bool sent = gimbal_can_send_axis_voltages(pitch_voltage, yaw_voltage);
        if (!sent)
            gimbal_yaw_control_reset_integral();
        record_pitch_spin(high_gear, spinning, pitch_voltage, sent);
    }

    const uint32_t now_ms = HAL_GetTick();  // SPI 采样可能跨毫秒
    const bool enabled = gimbal_remote_is_enabled(&remote, now_ms);
    gimbal_can_forward_remote(&remote, now_ms, gimbal_yaw_control_is_ready());
    Motor2006_Update(&remote, now_ms);
    gimbal_friction_wheels_update(enabled);//摩擦轮启动
    update_sd_leds(enabled);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CAN1_Init();
  MX_TIM6_Init();
  MX_TIM1_Init();
  MX_SPI1_Init();
  MX_CAN2_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
    RC_SBUS_Start(&huart3);  // 项目函数，在 USART3 上启动单字节中断接收

    gimbal_can_start();
    gimbal_friction_wheels_start();
    gimbal_attitude_start();  // 项目函数，在 SPI1 初始化后配置 BMI088
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1)
    {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
        update_gimbal();
    }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
    __disable_irq();  // CMSIS 内核接口，错误处理时关闭可屏蔽中断
    while (1)
    {
    }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
