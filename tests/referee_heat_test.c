#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bsp_usart.h"

/* The parser only uses UART and delay calls, not the FreeRTOS scheduler. */
#define INC_FREERTOS_H
#define INC_TASK_H
enum { USART_TRANSFER_DMA };
void USARTSend(USARTInstance *instance, uint8_t *data, uint16_t length, int mode);
void osDelay(uint32_t ticks);
#include REFEREE_SOURCE

_Static_assert(sizeof(ext_game_robot_state_t) == 13, "V1.9.0 robot status payload");
_Static_assert(sizeof(ext_power_heat_data_t) == 16, "V1.9.0 power/heat payload");

UART_HandleTypeDef huart1, huart5, huart9;
static uint32_t now_ms;
static USARTInstance receiver;
static void (*receive_callback)(void);

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return 0; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t value) { (void)value; }
void CANServiceTask(void) {}
void osDelay(uint32_t ticks) { (void)ticks; }
void USARTServiceInit(USARTInstance *instance) { assert(instance == &receiver); }
void USARTSend(USARTInstance *instance, uint8_t *data, uint16_t length, int mode)
{ (void)instance; (void)data; (void)length; (void)mode; }

USARTInstance *USARTRegister(USART_Init_Config_s *config)
{
    assert(config->usart_handle == &huart1);
    receive_callback = config->module_callback;
    receiver.recv_buff_size = config->recv_buff_size;
    return &receiver;
}

static void Receive(const uint8_t *data, unsigned length)
{
    assert(length <= receiver.recv_buff_size);
    memcpy(receiver.recv_buff, data, length);
    receiver.recv_len = length;
    receive_callback();
}

static unsigned Frame(uint16_t command, const uint8_t *payload, unsigned length, uint8_t *frame)
{
    memset(frame, 0, length + 9U);
    frame[0] = 0xa5;
    frame[1] = length;
    frame[2] = length >> 8;
    frame[5] = command;
    frame[6] = command >> 8;
    memcpy(frame + 7, payload, length);
    Append_CRC8_Check_Sum(frame, 5);
    Append_CRC16_Check_Sum(frame, length + 9U);
    return length + 9U;
}

int main(void)
{
    const uint8_t status[13] = {3, 2, 0xdc, 5, 0xdc, 5, 0x2c, 1, 0xf4, 1, 0x64, 0, 7};
    const uint8_t heat[16] = {0, 0, 0, 0, 0, 0, 0, 0, 60, 0, 0x0e, 1, 0x14, 1, 0x58, 2};
    uint8_t status_frame[22], heat_frame[25], other_frame[10], bad_frame[40];
    const uint8_t winner = 1;
    const unsigned status_length = Frame(ID_game_robot_state, status, sizeof(status), status_frame);
    const unsigned heat_length = Frame(ID_power_heat_data, heat, sizeof(heat), heat_frame);
    const unsigned other_length = Frame(ID_game_result, &winner, 1, other_frame);
    referee_info_t *info = RefereeInit(&huart1);
    assert(!RefereeHeatDataValid());
    for (unsigned i = 0; i < status_length; ++i)
    {
        Receive(status_frame + i, 1);
        assert(!RefereeHeatDataValid());
    }
    assert(info->GameRobotState.robot_id == 3);
    assert(info->GameRobotState.shooter_id1_17mm_cooling_rate == 300);
    assert(info->GameRobotState.shooter_id1_17mm_cooling_limit == 500);
    Receive(heat_frame, 8);
    assert(!RefereeHeatDataValid());
    Receive(heat_frame + 8, heat_length - 8);
    assert(RefereeHeatDataValid());
    assert(info->PowerHeatData.shooter_heat0 == 270);
    assert(info->PowerHeatData.shooter_heat1 == 276);
    assert(info->PowerHeatData.shooter_heat2 == 600);

    now_ms = 299;
    Receive(other_frame, other_length);
    assert(RefereeHeatDataValid());
    now_ms = 300;
    assert(!RefereeHeatDataValid());
    Receive(status_frame, status_length);
    assert(!RefereeHeatDataValid());
    now_ms = 310;
    Receive(heat_frame, heat_length);
    assert(RefereeHeatDataValid());
    now_ms = 600;
    Receive(heat_frame, heat_length);
    assert(!RefereeHeatDataValid());
    now_ms = 601;
    Receive(status_frame, status_length);
    assert(RefereeHeatDataValid());

    now_ms = 890;
    memcpy(bad_frame, status_frame, status_length);
    bad_frame[15] ^= 1;
    referee_daemon->temp_count = 1;
    Receive(bad_frame, status_length);
    assert(referee_daemon->temp_count == 1);
    assert(info->GameRobotState.shooter_id1_17mm_cooling_limit == 500);
    now_ms = 900;
    Receive(other_frame, other_length);
    assert(!RefereeHeatDataValid());
    Receive(heat_frame, heat_length);
    assert(RefereeHeatDataValid());
    now_ms = 901;
    assert(!RefereeHeatDataValid());
    // 非法长度（26B 既非 V1.9.0 13B 也非 legacy 27B）必须拒收且不喂狗。
    uint8_t wrong_len_status[26] = {0};
    unsigned bad_length = Frame(ID_game_robot_state, wrong_len_status, sizeof(wrong_len_status), bad_frame);
    referee_daemon->temp_count = 1;
    Receive(bad_frame, bad_length);
    assert(referee_daemon->temp_count == 1);
    assert(!RefereeHeatDataValid());
    // 兼容 legacy 27B 状态帧：应正确解析并刷新新鲜度。
    uint8_t legacy_status[27] = {0};
    legacy_status[0] = 3;
    legacy_status[1] = 2;
    legacy_status[6] = 0x2c; legacy_status[7] = 1;  // cooling_rate = 300
    legacy_status[8] = 0xf4; legacy_status[9] = 1;  // cooling_limit = 500
    unsigned legacy_len = Frame(ID_game_robot_state, legacy_status, sizeof(legacy_status), bad_frame);
    Receive(bad_frame, legacy_len);
    assert(RefereeHeatDataValid());
    assert(info->GameRobotState.shooter_id1_17mm_cooling_rate == 300);
    assert(info->GameRobotState.shooter_id1_17mm_cooling_limit == 500);
    now_ms = 902;
    Receive(status_frame, status_length);
    assert(RefereeHeatDataValid());

    now_ms = 1190;
    memcpy(bad_frame, heat_frame, heat_length);
    bad_frame[17] ^= 1;
    Receive(bad_frame, heat_length);
    assert(info->PowerHeatData.shooter_heat0 == 270);
    now_ms = 1200;
    Receive(status_frame, status_length);
    assert(!RefereeHeatDataValid());
    // 非法长度（15B 既非 V1.9.0 16B 也非 legacy 14B）必须拒收。
    uint8_t wrong_len_heat[15] = {0};
    bad_length = Frame(ID_power_heat_data, wrong_len_heat, sizeof(wrong_len_heat), bad_frame);
    Receive(bad_frame, bad_length);
    assert(!RefereeHeatDataValid());
    // 兼容 legacy 14B 热量帧。
    uint8_t legacy_heat[14] = {0};
    legacy_heat[10] = 0x0e; legacy_heat[11] = 1; // shooter_heat0 = 270
    legacy_len = Frame(ID_power_heat_data, legacy_heat, sizeof(legacy_heat), bad_frame);
    Receive(bad_frame, legacy_len);
    assert(RefereeHeatDataValid());
    assert(info->PowerHeatData.shooter_heat0 == 270);
    now_ms = 1501;
    Receive(status_frame, status_length);
    assert(!RefereeHeatDataValid());
    now_ms = 1502;
    memcpy(bad_frame, heat_frame, heat_length);
    bad_frame[4] ^= 1;
    Receive(bad_frame, heat_length);
    assert(!RefereeHeatDataValid());
    Receive(heat_frame, heat_length);
    assert(RefereeHeatDataValid());

    uint8_t combined[50] = {0x23, 0x53, 0};
    memcpy(combined + 3, status_frame, status_length);
    memcpy(combined + 3 + status_length, heat_frame, heat_length);
    Receive(combined, 3 + status_length + heat_length);
    assert(RefereeHeatDataValid());
    now_ms = 1802;
    Receive(status_frame, 8);
    now_ms = 2102;
    Receive(status_frame + 8, status_length - 8);
    assert(!RefereeHeatDataValid());
    Receive(combined, sizeof(combined));
    assert(RefereeHeatDataValid());

    now_ms = UINT32_MAX - 10U;
    Receive(combined, sizeof(combined));
    now_ms = 8;
    assert(RefereeHeatDataValid());
    now_ms = 289;
    assert(!RefereeHeatDataValid());
    puts("PASS production referee heat: V1.9.0 fields, split/combined/noisy frames, CRC/length rejection, independent freshness and tick wrap");
}
