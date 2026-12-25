#pragma once
#include <stdint.h>
typedef struct { int unused; } TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim3;
#define TIM_CHANNEL_4 0U
void __HAL_TIM_SetCompare(TIM_HandleTypeDef *htim, uint32_t ch, uint16_t cmp);
void HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t ch);
