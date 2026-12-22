#pragma once
#include <stdint.h>
#include "main.h"

struct SPI_HandleTypeDef {};
extern SPI_HandleTypeDef hspi1;
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef*, const uint8_t*,
                                          uint8_t*, uint16_t, uint32_t);
