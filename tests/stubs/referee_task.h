#pragma once
#include "main.h"
#include "referee_protocol.h"
typedef struct { ext_game_robot_state_t GameRobotState; ext_power_heat_data_t PowerHeatData; } referee_info_t;
typedef struct { int unused; } Referee_Interactive_info_t;
referee_info_t *UITaskInit(UART_HandleTypeDef *uart, Referee_Interactive_info_t *ui);
uint8_t RefereeHeatDataValid(void);
