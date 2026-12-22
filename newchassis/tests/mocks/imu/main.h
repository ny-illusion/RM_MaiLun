#pragma once
#include "can.h"

enum { GPIOA = 1, GPIOB = 2, GPIO_PIN_4 = 16, GPIO_PIN_0 = 1,
       GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 };
void HAL_GPIO_WritePin(int port, int pin, int state);
void HAL_Delay(uint32_t ms);
