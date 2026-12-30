#include "vision_telemetry.h"
#include "main.h"
#include "usart.h"

#include <string.h>

size_t VisionTelemetryBuildJustFloat(const attitude_t *att,
                                     const Vision_Tx_Debug_s *tx_dbg,
                                     uint8_t out_buf[VISION_TELEMETRY_FRAME_SIZE])
{
    if (out_buf == NULL)
        return 0U;

    float ch[VISION_TELEMETRY_CH_COUNT];
    memset(ch, 0, sizeof(ch));

    if (att != NULL)
    {
        ch[0] = att->Accel[0];
        ch[1] = att->Accel[1];
        ch[2] = att->Accel[2];
        ch[3] = att->Gyro[0];
        ch[4] = att->Gyro[1];
        ch[5] = att->Gyro[2];
        ch[6] = att->Yaw;
        ch[7] = att->Pitch;
    }

    if (tx_dbg != NULL)
    {
        ch[8] = tx_dbg->q[0];
        ch[9] = tx_dbg->q[1];
        ch[10] = tx_dbg->q[2];
        ch[11] = tx_dbg->q[3];
        ch[12] = tx_dbg->yaw_rad;
        ch[13] = tx_dbg->yaw_vel_rad;
        ch[14] = tx_dbg->pitch_rad;
        ch[15] = tx_dbg->pitch_vel_rad;
    }

    memcpy(out_buf, ch, sizeof(ch));
    out_buf[64] = 0x00U;
    out_buf[65] = 0x00U;
    out_buf[66] = 0x80U;
    out_buf[67] = 0x7FU;
    return VISION_TELEMETRY_FRAME_SIZE;
}

void VisionTelemetryPoll(const attitude_t *att, const Vision_Tx_Debug_s *tx_dbg)
{
#if VISION_UART7_TELEMETRY_ENABLE
    static uint8_t div_cnt;
    static uint8_t tx_idx;
    static uint8_t tx_buf[2][VISION_TELEMETRY_FRAME_SIZE];

    if (++div_cnt < VISION_TELEMETRY_DIVIDER)
        return;
    div_cnt = 0U;

    if (huart7.gState != HAL_UART_STATE_READY)
        return;

    tx_idx ^= 1U;
    uint8_t *buf = tx_buf[tx_idx];
    size_t len = VisionTelemetryBuildJustFloat(att, tx_dbg, buf);
    if (len > 0U)
        (void)HAL_UART_Transmit_IT(&huart7, buf, (uint16_t)len);
#else
    (void)att;
    (void)tx_dbg;
#endif
}
