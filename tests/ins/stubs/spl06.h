#pragma once

#include "i2c.h"
#include <stdint.h>

typedef struct { uint8_t data_ready; } SPL06_t;
uint8_t SPL06_Init(SPL06_t *dev, I2C_HandleTypeDef *bus);
void SPL06_Process_Data(SPL06_t *dev);
void SPL06_Start_Read_DMA(SPL06_t *dev);
