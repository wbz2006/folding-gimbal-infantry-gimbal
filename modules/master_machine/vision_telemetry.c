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

size_t VisionTelemetryBuildYawDiagJustFloat(const Vision_Yaw_Diag_s *diag,
                                            uint8_t out_buf[VISION_TELEMETRY_FRAME_SIZE])
{
    if (out_buf == NULL)
        return 0U;

    float ch[VISION_TELEMETRY_CH_COUNT];
    memset(ch, 0, sizeof(ch));

    if (diag != NULL)
    {
        ch[0] = diag->timestamp_ms;
        ch[1] = diag->yaw_target_deg;
        ch[2] = diag->yaw_actual_deg;
        ch[3] = diag->yaw_err_deg;
        ch[4] = diag->yaw_vel_actual_rad_s;
        ch[5] = diag->yaw_vel_ff_rad_s;
        ch[6] = diag->yaw_acc_ff_rad_s2;
        ch[7] = diag->yaw_speed_ref_rad_s;
        ch[8] = diag->yaw_speed_pid_out_nm;
        ch[9] = diag->yaw_torque_ff_nm;
        ch[10] = diag->yaw_torque_meas_nm;
        ch[11] = diag->vision_rx_yaw_deg;
        ch[12] = diag->vision_rx_mode;
        ch[13] = diag->vision_flags;
        ch[14] = diag->vision_frame_age_ms;
        ch[15] = diag->vision_parse_ok_cnt;
    }

    memcpy(out_buf, ch, sizeof(ch));
    out_buf[64] = 0x00U;
    out_buf[65] = 0x00U;
    out_buf[66] = 0x80U;
    out_buf[67] = 0x7FU;
    return VISION_TELEMETRY_FRAME_SIZE;
}

size_t VisionTelemetryBuildFireDiagJustFloat(const Vision_Fire_Diag_s *diag,
                                             uint8_t out_buf[VISION_TELEMETRY_FRAME_SIZE])
{
    if (out_buf == NULL)
        return 0U;

    float ch[VISION_TELEMETRY_CH_COUNT];
    memset(ch, 0, sizeof(ch));

    if (diag != NULL)
    {
        ch[0] = diag->timestamp_ms;
        ch[1] = diag->yaw_target_deg;
        ch[2] = diag->yaw_actual_deg;
        ch[3] = diag->yaw_err_deg;
        ch[4] = diag->yaw_vel_actual_rad_s;
        ch[5] = diag->vision_rx_mode;
        ch[6] = diag->vision_flags;
        ch[7] = diag->ctrl_source_flags;
        ch[8] = diag->shoot_load_mode;
        ch[9] = diag->shoot_rate_cmd;
        ch[10] = diag->loader_stop_flag;
        ch[11] = diag->loader_vel_des_rad_s;
        ch[12] = diag->loader_vel_meas_rad_s;
        ch[13] = diag->loader_torque_meas_nm;
        ch[14] = diag->vision_frame_age_ms;
        ch[15] = diag->vision_parse_ok_cnt;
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

void VisionTelemetryPollYawDiag(const Vision_Yaw_Diag_s *diag)
{
#if VISION_UART7_TELEMETRY_ENABLE
    static uint8_t div_cnt;
    static uint8_t tx_idx;
    static uint8_t tx_buf[2][VISION_TELEMETRY_FRAME_SIZE];

    if (++div_cnt < VISION_TELEMETRY_YAW_DIAG_DIVIDER)
        return;
    div_cnt = 0U;

    if (huart7.gState != HAL_UART_STATE_READY)
        return;

    tx_idx ^= 1U;
    uint8_t *buf = tx_buf[tx_idx];
    size_t len = VisionTelemetryBuildYawDiagJustFloat(diag, buf);
    if (len > 0U)
        (void)HAL_UART_Transmit_IT(&huart7, buf, (uint16_t)len);
#else
    (void)diag;
#endif
}

void VisionTelemetryPollFireDiag(const Vision_Fire_Diag_s *diag)
{
#if VISION_UART7_TELEMETRY_ENABLE
    static uint8_t div_cnt;
    static uint8_t tx_idx;
    static uint8_t tx_buf[2][VISION_TELEMETRY_FRAME_SIZE];

    if (++div_cnt < VISION_TELEMETRY_YAW_DIAG_DIVIDER)
        return;
    div_cnt = 0U;

    if (huart7.gState != HAL_UART_STATE_READY)
        return;

    tx_idx ^= 1U;
    uint8_t *buf = tx_buf[tx_idx];
    size_t len = VisionTelemetryBuildFireDiagJustFloat(diag, buf);
    if (len > 0U)
        (void)HAL_UART_Transmit_IT(&huart7, buf, (uint16_t)len);
#else
    (void)diag;
#endif
}
