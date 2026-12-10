/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file gpio.h
  * @brief GPIO 端口时钟配置的声明
  * @board 云台板
  * @vehicle_function 为串口和 CAN 等外设启用板上端口时钟
  * @inputs CubeMX 指定的 GPIO 端口
  * @outputs MX_GPIO_Init 初始化函数声明
  * @dependencies STM32F4 HAL GPIO 和 RCC
  * @note 重构说明：本文件行为与原代码保持一致。main 在其他板级外设之前调用 MX_GPIO_Init。
  *
  * This file contains all the function prototypes for
  *          the gpio.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __GPIO_H__
#define __GPIO_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */
/* USER CODE END Private defines */

void MX_GPIO_Init(void);

/* USER CODE BEGIN Prototypes */
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif
#endif /*__ GPIO_H__ */

