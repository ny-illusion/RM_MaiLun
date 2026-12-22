/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file can.h
  * @brief CAN1、CAN2 外设、引脚与中断配置的声明
  * @board 云台板
  * @vehicle_function 连接板间遥控链路和电机反馈总线
  * @inputs APB1 时钟、CAN1 的 PD0/PD1 和 CAN2 的 PB5/PB6
  * @outputs 板级外设句柄与初始化函数声明
  * @dependencies STM32F4 HAL CAN、RCC、GPIO、NVIC
  * @note main 初始化两路 CAN，应用层配置共享的接收过滤器。
  *
  * This file contains all the function prototypes for
  *          the can.c file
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
#ifndef __CAN_H__
#define __CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

extern CAN_HandleTypeDef hcan1;

extern CAN_HandleTypeDef hcan2;

/* USER CODE BEGIN Private defines */
/* USER CODE END Private defines */

void MX_CAN1_Init(void);
void MX_CAN2_Init(void);

/* USER CODE BEGIN Prototypes */
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H__ */

