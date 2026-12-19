#pragma once
#include "task.h"
typedef struct { uint32_t ccr[4]; } TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim3, htim5;
#define TIM_CHANNEL_1 0
#define TIM_CHANNEL_2 1
#define TIM_CHANNEL_3 2
#define TIM_CHANNEL_4 3
#define __HAL_TIM_SetCompare(timer, channel, value) ((timer)->ccr[channel] = (value))
#define __HAL_TIM_GET_COMPARE(timer, channel) ((timer)->ccr[channel])
uint32_t HAL_GetTick(void);
void vTaskDelay(TickType_t ticks);
