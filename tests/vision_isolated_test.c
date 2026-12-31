#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "vision_crc.h"
#include "gimbal_frame.h"
#include "master_process.h"
#include "vision_controller.h"
#include "vision_telemetry.h"
#include "daemon.h"
#include "bsp_usb.h"

#define TEST_DEG_TO_RAD 0.01745329252f
#define TEST_RAD_TO_DEG 57.295779513f
#define TEST_ASSERT_NEAR(a, b, tol) assert(fabsf((a) - (b)) <= (tol))

/* 主机测试基础 HAL / USB 模拟桩 */
static uint32_t test_tick_ms = 1000u;
static uint8_t mock_usb_rx_buf[2048];
static USB_Init_Config_s mock_usb_cfg;
static uint8_t mock_usb_tx_last[64];
static uint16_t mock_usb_tx_last_len;
static uint32_t mock_usb_tx_count;
static uint8_t mock_usb_tx_ret = USBD_OK;
static uint8_t mock_rx_during_usb_init = 0u;
static uint8_t mock_late_irq_inject = 0u;
static uint8_t mock_late_irq_frame[29];
static uint32_t mock_primask_depth = 0u;
UART_HandleTypeDef huart7 = {.gState = HAL_UART_STATE_READY};
static uint32_t mock_uart7_tx_count = 0u;
static uint16_t mock_uart7_last_len = 0u;

int HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t length)
{
    (void)data;
    if (uart == &huart7)
    {
        mock_uart7_tx_count++;
        mock_uart7_last_len = length;
    }
    return 0;
}

static void mock_usb_feed(const uint8_t *data, uint16_t len);

uint32_t HAL_GetTick(void) { return test_tick_ms; }
uint32_t __get_PRIMASK(void) { return mock_primask_depth; }
void __disable_irq(void) { mock_primask_depth++; }
void __set_PRIMASK(uint32_t value)
{
    mock_primask_depth = value;
    /* 模拟 DaemonTask 刚退出关中断区、调用迟到离线回调前，USB ISR 抢占并送入新帧恢复在线 */
    if (value == 0u && mock_late_irq_inject)
    {
        mock_late_irq_inject = 0u;
        mock_usb_feed(mock_late_irq_frame, 29u);
    }
}
void CANServiceTask(void) {}

uint8_t *USBInit(USB_Init_Config_s usb_conf)
{
    mock_usb_cfg = usb_conf;
    memset(mock_usb_rx_buf, 0, sizeof(mock_usb_rx_buf));
    if (mock_rx_during_usb_init && mock_usb_cfg.rx_cbk != NULL)
    {
        mock_rx_during_usb_init = 0u;
        mock_usb_cfg.rx_cbk(29u);
    }
    return mock_usb_rx_buf;
}

uint8_t USBTransmit(uint8_t *buffer, uint16_t len)
{
    if (mock_usb_tx_ret != USBD_OK)
        return mock_usb_tx_ret;
    if (len <= sizeof(mock_usb_tx_last))
        memcpy(mock_usb_tx_last, buffer, len);
    mock_usb_tx_last_len = len;
    mock_usb_tx_count++;
    return USBD_OK;
}

static void mock_usb_feed(const uint8_t *data, uint16_t len)
{
    assert(mock_usb_cfg.rx_cbk != NULL);
    assert(len <= sizeof(mock_usb_rx_buf));
    memcpy(mock_usb_rx_buf, data, len);
    mock_usb_cfg.rx_cbk(len);
}

static void mock_usb_tx_complete(void)
{
    if (mock_usb_cfg.tx_cbk != NULL)
        mock_usb_cfg.tx_cbk(mock_usb_tx_last_len);
}

static void mock_usb_reset(void)
{
    if (mock_usb_cfg.reset_cbk != NULL)
        mock_usb_cfg.reset_cbk();
}

static float read_le_float(const uint8_t *p)
{
    float v;
    memcpy(&v, p, sizeof(v));
    return v;
}

static void write_le_float(uint8_t *p, float v)
{
    memcpy(p, &v, sizeof(v));
}

static void build_sp_rx_frame(uint8_t out[29], uint8_t mode,
                              float yaw_rad, float yaw_vel_rad, float yaw_acc_rad,
                              float pitch_rad, float pitch_vel_rad, float pitch_acc_rad)
{
    memset(out, 0, 29u);
    out[0] = VISION_SP_HEAD_0;
    out[1] = VISION_SP_HEAD_1;
    out[2] = mode;
    write_le_float(out + 3u, yaw_rad);
    write_le_float(out + 7u, yaw_vel_rad);
    write_le_float(out + 11u, yaw_acc_rad);
    write_le_float(out + 15u, pitch_rad);
    write_le_float(out + 19u, pitch_vel_rad);
    write_le_float(out + 23u, pitch_acc_rad);
    Vision_Append_CRC16_Check_Sum(out, 29u);
}

static void test_vision_crc16(void)
{
    uint8_t frame[29];
    memset(frame, 0, sizeof(frame));
    frame[0] = 0x53u;
    frame[1] = 0x50u;
    frame[2] = 2u;
    frame[3] = 0x12u;
    frame[4] = 0x34u;
    frame[26] = 0xA5u;

    Vision_Append_CRC16_Check_Sum(frame, sizeof(frame));
    assert(Vision_Verify_CRC16_Check_Sum(frame, sizeof(frame)) == 1u);

    uint16_t expected = Vision_Get_CRC16_Check_Sum(frame, sizeof(frame) - 2u, 0xFFFFu);
    assert(frame[27] == (uint8_t)(expected & 0xFFu));
    assert(frame[28] == (uint8_t)((expected >> 8) & 0xFFu));

    /* 单比特翻转必须校验失败 */
    frame[10] ^= 0x01u;
    assert(Vision_Verify_CRC16_Check_Sum(frame, sizeof(frame)) == 0u);

    /* 文档标准测试串 "123456789" 的 CRC16 校验值必须为 0x6F91 */
    const uint8_t std_vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    assert(Vision_Get_CRC16_Check_Sum(std_vec, 9u, 0xFFFFu) == 0x6F91u);

    /* 空指针与短长度保护 */
    assert(Vision_Verify_CRC16_Check_Sum(NULL, sizeof(frame)) == 0u);
    assert(Vision_Verify_CRC16_Check_Sum(frame, 2u) == 0u);
    assert(Vision_Get_CRC16_Check_Sum(NULL, 10u, 0xFFFFu) == 0xFFFFu);
    Vision_Append_CRC16_Check_Sum(NULL, sizeof(frame));
    Vision_Append_CRC16_Check_Sum(frame, 2u);
}

static void test_gimbal_frame_transform(void)
{
    float q_out[4], angles[3], rates[2];

    /* 1. MC02 默认预设 (INS: X左/Y后/Z上 -> 视觉 FLU: X前/Y左/Z上, C = Rz(+90deg))
     * 绕 +X_ins (向左轴) 正转 +10deg 对应低头，在视觉 FLU 系绕 +Y_vis (向左轴) 同号为 +10deg。 */
    float half_pitch = 10.0f * TEST_DEG_TO_RAD * 0.5f;
    float q_mc02_pitch[4] = {cosf(half_pitch), sinf(half_pitch), 0.0f, 0.0f};
    float gyro_pitch[3] = {1.2f, 0.0f, 0.0f};
    assert(GimbalFrameFromIMU(q_mc02_pitch, gyro_pitch, q_out, angles, rates) == 1);
    TEST_ASSERT_NEAR(q_out[0], cosf(half_pitch), 1e-5f);
    TEST_ASSERT_NEAR(q_out[1], 0.0f, 1e-5f);
    TEST_ASSERT_NEAR(q_out[2], sinf(half_pitch), 1e-5f);
    TEST_ASSERT_NEAR(q_out[3], 0.0f, 1e-5f);
    TEST_ASSERT_NEAR(angles[0], 0.0f, 1e-5f);
    TEST_ASSERT_NEAR(angles[1], 10.0f * TEST_DEG_TO_RAD, 1e-5f);
    TEST_ASSERT_NEAR(angles[2], 0.0f, 1e-5f);
    TEST_ASSERT_NEAR(rates[0], 0.0f, 1e-5f);
    TEST_ASSERT_NEAR(rates[1], 1.2f, 1e-5f);

    /* 绕 +Z_ins (向上轴) 正转 +30deg (左转)，在视觉 FLU 系仍为 +30deg，yaw_vel = gyro[2]。 */
    float half_yaw = 30.0f * TEST_DEG_TO_RAD * 0.5f;
    float q_mc02_yaw[4] = {cosf(half_yaw), 0.0f, 0.0f, sinf(half_yaw)};
    float gyro_yaw[3] = {0.0f, 0.0f, 2.5f};
    assert(GimbalFrameFromIMU(q_mc02_yaw, gyro_yaw, q_out, angles, rates) == 1);
    TEST_ASSERT_NEAR(angles[0], 30.0f * TEST_DEG_TO_RAD, 1e-5f);
    TEST_ASSERT_NEAR(angles[1], 0.0f, 1e-5f);
    TEST_ASSERT_NEAR(rates[0], 2.5f, 1e-5f);
    TEST_ASSERT_NEAR(rates[1], 0.0f, 1e-5f);

    /* 2. C 板预设 (INS: X后/Y右/Z上, C = Rz(180deg))：q_out = (w, -x, -y, z) */
    float q_c_board[4] = {cosf(half_pitch), 0.0f, sinf(half_pitch), 0.0f};
    float gyro_c_board[3] = {0.0f, 1.0f, 0.5f};
    assert(GimbalFrameFromIMUEx(GIMBAL_FRAME_MOUNT_C_BOARD_BACK_RIGHT_UP,
                                q_c_board, gyro_c_board, q_out, angles, rates) == 1);
    TEST_ASSERT_NEAR(angles[1], -10.0f * TEST_DEG_TO_RAD, 1e-5f);
    TEST_ASSERT_NEAR(rates[0], 0.5f / cosf(10.0f * TEST_DEG_TO_RAD), 1e-5f);
    TEST_ASSERT_NEAR(rates[1], -1.0f, 1e-5f);

    /* 3. FLU 恒等预设：直接透传 */
    assert(GimbalFrameFromIMUEx(GIMBAL_FRAME_MOUNT_FLU_IDENTITY,
                                q_c_board, gyro_c_board, q_out, angles, rates) == 1);
    TEST_ASSERT_NEAR(angles[1], 10.0f * TEST_DEG_TO_RAD, 1e-5f);
    TEST_ASSERT_NEAR(rates[1], 1.0f, 1e-5f);

    /* 3.1 预设 ④ 右旋 90° (X右/Y前/Z上) 与 ⑤ 翻面 180° 倒装 (X前/Y右/Z下) */
    float half_up = -15.0f * TEST_DEG_TO_RAD * 0.5f; /* 抬枪 15deg -> 视觉 pitch = -15deg */
    /* 在 ④ 中向左轴为 -X_ins，抬头绕 -X_ins 负转即绕 +X_ins 正转 +15deg */
    float q_right_fwd_up[4] = {cosf(-half_up), sinf(-half_up), 0.0f, 0.0f};
    float gyro_right_fwd_up[3] = {1.5f, 0.0f, 0.0f};
    assert(GimbalFrameFromIMUEx(GIMBAL_FRAME_MOUNT_RIGHT_FWD_UP,
                                q_right_fwd_up, gyro_right_fwd_up, q_out, angles, rates) == 1);
    TEST_ASSERT_NEAR(angles[1], -15.0f * TEST_DEG_TO_RAD, 1e-5f);
    TEST_ASSERT_NEAR(rates[1], -1.5f, 1e-5f);
    assert(GimbalGunWorldFz(q_out) > 0.25f); /* 抬枪 15deg 时 fz = sin(15deg) ≈ +0.2588 > 0 */
    /* 四元数双覆盖 q == -q：取反后 fz 符号不变 */
    float q_neg[4] = {-q_out[0], -q_out[1], -q_out[2], -q_out[3]};
    TEST_ASSERT_NEAR(GimbalGunWorldFz(q_neg), GimbalGunWorldFz(q_out), 1e-6f);

    /* 在 ⑤ (X前/Y右/Z下) 水平倒装静止时 q_init=(0,1,0,0)，输出必须对齐到单位四元数 (1,0,0,0) */
    float q_upside_down_init[4] = {0.0f, 1.0f, 0.0f, 0.0f};
    float gyro_upside_down[3] = {0.0f, 1.0f, -2.0f};
    assert(GimbalFrameFromIMUEx(GIMBAL_FRAME_MOUNT_FWD_RIGHT_DOWN,
                                q_upside_down_init, gyro_upside_down, q_out, angles, rates) == 1);
    TEST_ASSERT_NEAR(q_out[0], 1.0f, 1e-5f);
    TEST_ASSERT_NEAR(angles[0], 0.0f, 1e-5f);
    TEST_ASSERT_NEAR(angles[1], 0.0f, 1e-5f);
    TEST_ASSERT_NEAR(rates[0], 2.0f, 1e-5f);  /* r = -gz = +2 */
    TEST_ASSERT_NEAR(rates[1], -1.0f, 1e-5f); /* q_rate = -gy = -1 */

    /* 3.2 通用任意安装矩阵版：代入现车反装 180° 应与预设 ② 完全一致 */
    const float B_180[3][3] = {{-1.0f, 0.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const float qA_180[4] = {0.0f, 0.0f, 0.0f, -1.0f};
    const float qB_180[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    assert(GimbalFrameFromIMU_CustomMount(q_c_board, gyro_c_board, B_180, qA_180, qB_180,
                                          q_out, angles, rates) == 1);
    TEST_ASSERT_NEAR(angles[1], -10.0f * TEST_DEG_TO_RAD, 1e-5f);
    TEST_ASSERT_NEAR(rates[0], 0.5f / cosf(10.0f * TEST_DEG_TO_RAD), 1e-5f);
    TEST_ASSERT_NEAR(rates[1], -1.0f, 1e-5f);

    /* 3.3 通用安装矩阵含 NaN 时必须拒绝 */
    const float B_nan[3][3] = {{NAN, 0.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    assert(GimbalFrameFromIMU_CustomMount(q_c_board, gyro_c_board, B_nan, qA_180, qB_180,
                                          q_out, angles, rates) == 0);

    /* 4. GimbalYawOffsetQuaternion：扣除 +30deg 零位后航向归零 */
    float q_offset[4] = {cosf(half_yaw), 0.0f, 0.0f, sinf(half_yaw)};
    GimbalYawOffsetQuaternion(q_offset, 30.0f);
    TEST_ASSERT_NEAR(q_offset[0], 1.0f, 1e-5f);
    TEST_ASSERT_NEAR(q_offset[3], 0.0f, 1e-5f);

    /* 5. 异常输入保护：NaN、零模与俯仰 +90deg 奇异点 */
    float q_nan[4] = {NAN, 0.0f, 0.0f, 0.0f};
    assert(GimbalFrameFromIMU(q_nan, gyro_yaw, q_out, angles, rates) == 0);
    TEST_ASSERT_NEAR(q_out[0], 1.0f, 1e-6f);
    float q_zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    assert(GimbalFrameFromIMU(q_zero, gyro_yaw, q_out, angles, rates) == 0);

    float half_90 = 90.0f * TEST_DEG_TO_RAD * 0.5f;
    float q_gimbal_lock[4] = {cosf(half_90), sinf(half_90), 0.0f, 0.0f};
    assert(GimbalFrameFromIMU(q_gimbal_lock, gyro_yaw, q_out, angles, rates) == 1);
    assert(isfinite(rates[0]) && isfinite(rates[1]));
    TEST_ASSERT_NEAR(rates[0], 0.0f, 1e-5f);
}

static void test_master_process_sp_protocol(void)
{
    mock_usb_tx_count = 0u;
    mock_usb_tx_ret = USBD_OK;
    test_tick_ms = 1000u;

    Vision_Recv_Data_s *rx_ptr = VisionInit(NULL);
    assert(rx_ptr != NULL);
    assert(mock_usb_cfg.rx_cbk != NULL);
    assert(mock_usb_cfg.tx_cbk != NULL);
    assert(mock_usb_cfg.reset_cbk != NULL);

    /* 1. 上行 43B 帧打包、默认弹速回退与 CRC16 */
    float half_pitch = 10.0f * TEST_DEG_TO_RAD * 0.5f;
    float imu_q[4] = {cosf(half_pitch), sinf(half_pitch), 0.0f, 0.0f};
    float imu_gyro[3] = {1.0f, 0.0f, 0.5f};
    VisionSetFlag(COLOR_RED, VISION_MODE_AIM, 0.0f); /* 非法弹速应回退到当前实测默认弹速 17.0f */
    VisionSetBulletCount(42u);
    VisionSetIMUAltitude(imu_q, imu_gyro);
    VisionSend();

    assert(mock_usb_tx_count == 1u);
    assert(mock_usb_tx_last_len == 43u);
    assert(mock_usb_tx_last[0] == 0x53u && mock_usb_tx_last[1] == 0x50u);
    assert(mock_usb_tx_last[2] == VISION_SP_MODE_AIM);
    assert(Vision_Verify_CRC16_Check_Sum(mock_usb_tx_last, 43u) == 1u);
    TEST_ASSERT_NEAR(read_le_float(mock_usb_tx_last + 3u), cosf(half_pitch), 1e-5f);
    TEST_ASSERT_NEAR(read_le_float(mock_usb_tx_last + 11u), sinf(half_pitch), 1e-5f);
    TEST_ASSERT_NEAR(read_le_float(mock_usb_tx_last + 27u), 10.0f * TEST_DEG_TO_RAD, 1e-5f);
    TEST_ASSERT_NEAR(VISION_DEFAULT_BULLET_SPEED_MPS, 17.0f, 1e-5f);
    TEST_ASSERT_NEAR(read_le_float(mock_usb_tx_last + 35u), VISION_DEFAULT_BULLET_SPEED_MPS, 1e-5f);
    uint16_t sent_count = (uint16_t)mock_usb_tx_last[39] | ((uint16_t)mock_usb_tx_last[40] << 8);
    assert(sent_count == 42u);

    /* 1.1 观测结构体 vision_debug_tx 与 JustFloat 16 路采数帧校验 */
    assert(vision_debug_tx.src_ok == 1u);
    TEST_ASSERT_NEAR(vision_debug_tx.norm2, 1.0f, 1e-4f);
    TEST_ASSERT_NEAR(vision_debug_tx.pitch_rad, 10.0f * TEST_DEG_TO_RAD, 1e-5f);
    assert(vision_debug_tx.gun_fz < -0.15f); /* 低头 10deg 时 fz = -sin(10deg) ≈ -0.1736 */

    attitude_t mock_att = {
        .Gyro = {1.0f, 0.2f, 0.5f},
        .Accel = {0.1f, -1.7f, 9.65f},
        .Roll = 0.0f,
        .Pitch = 10.0f,
        .Yaw = 0.0f,
        .YawTotalAngle = 0.0f,
    };
    uint8_t jf_buf[VISION_TELEMETRY_FRAME_SIZE];
    Vision_Tx_Debug_s tx_copy;
    VisionGetTxDebugSnapshot(&tx_copy);
    assert(VisionTelemetryBuildJustFloat(&mock_att, &tx_copy, jf_buf) == VISION_TELEMETRY_FRAME_SIZE);
    assert(VISION_TELEMETRY_FRAME_SIZE == 68u);
    assert(jf_buf[64] == 0x00u && jf_buf[65] == 0x00u && jf_buf[66] == 0x80u && jf_buf[67] == 0x7Fu);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 0u), 0.1f, 1e-5f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 8u), 9.65f, 1e-5f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 28u), 10.0f, 1e-5f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 32u), cosf(half_pitch), 1e-5f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 56u), 10.0f * TEST_DEG_TO_RAD, 1e-5f);

    /* 4 分频 50 Hz 触发校验 (IMU 标定模式) */
    mock_uart7_tx_count = 0u;
    for (int i = 0; i < 4; ++i)
        VisionTelemetryPoll(&mock_att, &tx_copy);
    assert(mock_uart7_tx_count == 1u && mock_uart7_last_len == 68u);

    /* 1.2 自瞄 Yaw 闭环 16 路诊断帧打包与 2 分频 100 Hz 触发校验 */
    Vision_Yaw_Diag_s mock_diag = {
        .timestamp_ms = 1234.0f,
        .yaw_target_deg = 385.0f,
        .yaw_actual_deg = 370.0f,
        .yaw_err_deg = 15.0f,
        .yaw_vel_actual_rad_s = 1.25f,
        .yaw_vel_ff_rad_s = 1.05f,
        .yaw_acc_ff_rad_s2 = 2.5f,
        .yaw_speed_ref_rad_s = 4.8f,
        .yaw_speed_pid_out_nm = 1.8f,
        .yaw_torque_ff_nm = 0.25f,
        .yaw_torque_meas_nm = 2.0f,
        .vision_rx_yaw_deg = 25.0f,
        .vision_rx_mode = 2.0f,
        .vision_flags = 15.0f,
        .vision_frame_age_ms = 8.0f,
        .vision_parse_ok_cnt = 99.0f,
    };
    memset(jf_buf, 0, sizeof(jf_buf));
    assert(VisionTelemetryBuildYawDiagJustFloat(&mock_diag, jf_buf) == VISION_TELEMETRY_FRAME_SIZE);
    assert(jf_buf[64] == 0x00u && jf_buf[65] == 0x00u && jf_buf[66] == 0x80u && jf_buf[67] == 0x7Fu);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 0u), 1234.0f, 1e-4f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 4u), 385.0f, 1e-4f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 12u), 15.0f, 1e-4f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 36u), 0.25f, 1e-4f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 52u), 15.0f, 1e-4f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 60u), 99.0f, 1e-4f);

    mock_uart7_tx_count = 0u;
    for (int i = 0; i < 2; ++i)
        VisionTelemetryPollYawDiag(&mock_diag);
    assert(mock_uart7_tx_count == 1u && mock_uart7_last_len == 68u);

    /* 1.3 火控与拨弹盘联合诊断 16 路打包与 100 Hz 分频校验 */
    Vision_Fire_Diag_s mock_fdiag = {
        .timestamp_ms = 2345.0f,
        .yaw_target_deg = 12.0f,
        .yaw_actual_deg = 11.5f,
        .yaw_err_deg = 0.5f,
        .yaw_vel_actual_rad_s = 0.8f,
        .vision_rx_mode = 1.0f,
        .vision_flags = 7.0f,
        .ctrl_source_flags = 14.0f,
        .shoot_load_mode = 0.0f,
        .shoot_rate_cmd = 8.0f,
        .loader_stop_flag = 0.0f,
        .loader_vel_des_rad_s = 0.0f,
        .loader_vel_meas_rad_s = -4.2f,
        .loader_torque_meas_nm = -0.3f,
        .vision_frame_age_ms = 6.0f,
        .vision_parse_ok_cnt = 321.0f,
    };
    memset(jf_buf, 0, sizeof(jf_buf));
    assert(VisionTelemetryBuildFireDiagJustFloat(&mock_fdiag, jf_buf) == VISION_TELEMETRY_FRAME_SIZE);
    assert(jf_buf[64] == 0x00u && jf_buf[65] == 0x00u && jf_buf[66] == 0x80u && jf_buf[67] == 0x7Fu);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 20u), 1.0f, 1e-4f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 28u), 14.0f, 1e-4f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 48u), -4.2f, 1e-4f);
    TEST_ASSERT_NEAR(read_le_float(jf_buf + 60u), 321.0f, 1e-4f);
    mock_uart7_tx_count = 0u;
    for (int i = 0; i < 2; ++i)
        VisionTelemetryPollFireDiag(&mock_fdiag);
    assert(mock_uart7_tx_count == 1u && mock_uart7_last_len == 68u);

    /* 2. USB 发送忙锁死与 reset_cbk 重枚举恢复 */
    uint32_t busy_before = vision_debug_tx_busy_skip_cnt;
    VisionSend(); /* 上一帧未完成 tx_cbk，必须跳过 */
    assert(mock_usb_tx_count == 1u);
    assert(vision_debug_tx_busy_skip_cnt == busy_before + 1u);
    mock_usb_reset(); /* 模拟总线重枚举/拔插释放 tx_busy */
    VisionSetFlag(COLOR_BLUE, VISION_MODE_AIM, 24.5f);
    VisionSend();
    assert(mock_usb_tx_count == 2u);
    TEST_ASSERT_NEAR(read_le_float(mock_usb_tx_last + 35u), 24.5f, 1e-5f);
    mock_usb_tx_complete();

    /* 3. 下行 29B 半帧分片接收 */
    uint8_t frame1[29];
    build_sp_rx_frame(frame1, VISION_RX_MODE_CONTROL,
                      30.0f * TEST_DEG_TO_RAD, 10.0f * TEST_DEG_TO_RAD, 2.0f * TEST_DEG_TO_RAD,
                      -5.0f * TEST_DEG_TO_RAD, -3.0f * TEST_DEG_TO_RAD, 1.0f * TEST_DEG_TO_RAD);
    test_tick_ms = 1020u;
    mock_usb_feed(frame1, 10u);
    Vision_Recv_Data_s snap;
    uint32_t fid = 0u, rx_tick = 0u;
    Vision_Fire_Event_s fire_ev = {0};
    assert(VisionGetFireSnapshot(&snap, &fid, &rx_tick, &fire_ev) == 1u);
    assert(fid == 0u);
    mock_usb_feed(frame1 + 10u, 19u);
    assert(VisionIsOnline() == 1u);
    assert(VisionGetFireSnapshot(&snap, &fid, &rx_tick, &fire_ev) == 1u);
    assert(fid == 1u && rx_tick == 1020u);
    assert(snap.mode == VISION_RX_MODE_CONTROL);
    TEST_ASSERT_NEAR(snap.yaw, 30.0f, 1e-4f);
    TEST_ASSERT_NEAR(snap.pitch, -5.0f, 1e-4f);
    TEST_ASSERT_NEAR(snap.yaw_vel, 10.0f, 1e-4f);
    assert(fire_ev.sequence == 0u);

    /* 4. 垃圾前缀 + 重叠帧头 0x53 0x53 0x50 + 两帧粘包 (mode: 2 -> 1 保留开火上升沿事件) */
    uint8_t frame2[29], frame3[29];
    build_sp_rx_frame(frame2, VISION_RX_MODE_CONTROL_AND_FIRE,
                      45.0f * TEST_DEG_TO_RAD, 0.0f, 0.0f, 2.0f * TEST_DEG_TO_RAD, 0.0f, 0.0f);
    build_sp_rx_frame(frame3, VISION_RX_MODE_CONTROL,
                      50.0f * TEST_DEG_TO_RAD, 0.0f, 0.0f, 3.0f * TEST_DEG_TO_RAD, 0.0f, 0.0f);
    uint8_t coalesced[2 + 29 + 29];
    coalesced[0] = 0xAAu;
    coalesced[1] = VISION_SP_HEAD_0; /* 紧接真实帧头 0x53 0x50 形成 0x53 0x53 0x50 重叠头 */
    memcpy(coalesced + 2u, frame2, 29u);
    memcpy(coalesced + 2u + 29u, frame3, 29u);
    test_tick_ms = 1040u;
    mock_usb_feed(coalesced, (uint16_t)sizeof(coalesced));

    assert(VisionGetFireSnapshot(&snap, &fid, &rx_tick, &fire_ev) == 1u);
    assert(fid == 3u && rx_tick == 1040u);
    assert(snap.mode == VISION_RX_MODE_CONTROL);
    TEST_ASSERT_NEAR(snap.yaw, 50.0f, 1e-4f);
    assert(fire_ev.sequence == 1u && fire_ev.rx_tick_ms == 1040u);

    /* 5. CRC 损坏帧与 NaN 数值帧必须被拒绝且不推进 frame_id */
    uint8_t bad_crc[29];
    memcpy(bad_crc, frame3, 29u);
    bad_crc[28] ^= 0xFFu;
    uint32_t crc_fail_before = vision_debug_crc_fail_cnt;
    mock_usb_feed(bad_crc, 29u);
    assert(vision_debug_crc_fail_cnt == crc_fail_before + 1u);

    uint8_t bad_nan[29];
    build_sp_rx_frame(bad_nan, VISION_RX_MODE_CONTROL, NAN, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    uint32_t val_fail_before = vision_debug_value_fail_cnt;
    mock_usb_feed(bad_nan, 29u);
    assert(vision_debug_value_fail_cnt == val_fail_before + 1u);
    assert(VisionGetSnapshot(&snap, &fid) == 1u && fid == 3u);

    /* 6. Daemon 超时离线清空缓存 */
    for (int i = 0; i < 35; ++i)
        DaemonTask();
    assert(VisionIsOnline() == 0u);
    assert(VisionGetSnapshot(&snap, &fid) == 1u);
    assert(snap.mode == 0u && snap.yaw == 0.0f && snap.pitch == 0.0f);

    /* 7. 独立审查回归：高速甩枪角速度 (1500 deg/s) 不得被误清零 */
    mock_usb_tx_complete();
    VisionSetAltitude(10.0f, 5.0f, 0.0f, 1500.0f, -1200.0f, imu_q);
    VisionSend();
    TEST_ASSERT_NEAR(read_le_float(mock_usb_tx_last + 23u), 1500.0f * TEST_DEG_TO_RAD, 1e-4f);
    TEST_ASSERT_NEAR(read_le_float(mock_usb_tx_last + 31u), -1200.0f * TEST_DEG_TO_RAD, 1e-4f);
    mock_usb_tx_complete();

    /* 8. 独立审查回归：迟到 VisionOfflineCallback 不得清空临界区外刚被 USB ISR 恢复的新帧 */
    build_sp_rx_frame(frame1, VISION_RX_MODE_CONTROL,
                      12.0f * TEST_DEG_TO_RAD, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    mock_usb_feed(frame1, 29u);
    assert(VisionIsOnline() == 1u);
    /* 先推进 30 次使 temp_count 恰好减到 0（尚在最后一次不触发回调） */
    for (int i = 0; i < 30; ++i)
        DaemonTask();
    /* 第 31 次 DaemonTask 决定调用 VisionOfflineCallback；在恢复中断的瞬间由 ISR 注入新帧 */
    build_sp_rx_frame(mock_late_irq_frame, VISION_RX_MODE_CONTROL_AND_FIRE,
                      25.0f * TEST_DEG_TO_RAD, 0.0f, 0.0f, -2.0f * TEST_DEG_TO_RAD, 0.0f, 0.0f);
    mock_late_irq_inject = 1u;
    DaemonTask();
    assert(VisionIsOnline() == 1u);
    assert(VisionGetSnapshot(&snap, &fid) == 1u);
    assert(snap.mode == VISION_RX_MODE_CONTROL_AND_FIRE);
    TEST_ASSERT_NEAR(snap.yaw, 25.0f, 1e-4f);

    /* 9. 独立审查回归：VisionInit 在 USBInit 期间必须关中断且 rx_cbk 具备 NULL 保护 */
    mock_rx_during_usb_init = 1u;
    VisionInit(NULL);
    assert(mock_primask_depth == 0u);
}

static void test_vision_controller(void)
{
    VisionControllerInstance ctrl;
    Vision_Controller_Config_s cfg = VisionControllerDefaultConfig();
    cfg.pitch_min_deg = -15.0f;
    cfg.pitch_max_deg = 15.0f;
    cfg.control_timeout_ms = 50.0f;
    cfg.yaw_max_step_deg = 90.0f;
    cfg.fire_policy = VISION_FIRE_POLICY_MODE2_EDGE;
    VisionControllerInit(&ctrl, &cfg);

    Vision_Gimbal_Feedback_s fb = {
        .now_ms = 2000u,
        .allow_control = 1u,
        .vision_online = 1u,
        .current_yaw_single_deg = -10.0f,
        .current_yaw_total_deg = 710.0f,
        .current_pitch_deg = 3.0f,
        .yaw_limit_enable = 0u,
        .yaw_min_deg = 0.0f,
        .yaw_max_deg = 0.0f,
    };
    Vision_Recv_Data_s frame = {
        .mode = VISION_RX_MODE_CONTROL,
        .yaw = 15.0f,
        .yaw_vel = 60.0f,
        .yaw_acc = 120.0f,
        .pitch = 6.0f,
        .pitch_vel = 20.0f,
        .pitch_acc = 40.0f,
    };
    Vision_Fire_Event_s ev = {.sequence = 5u, .rx_tick_ms = 1995u};
    Vision_Ctrl_Output_s out;

    /* 1. 首次切入自瞄时记录基线 frame_id=10，未见更新帧前必须保持当前姿态不跳变 */
    VisionControllerStep(&ctrl, &fb, &frame, 10u, 1995u, &ev, &out);
    assert(out.tracking_valid == 0u);
    assert(out.friction_on == 1u);
    assert(out.fire_active == 0u && out.fire_edge_trigger == 0u);
    TEST_ASSERT_NEAR(out.yaw_target_deg, 710.0f, 1e-4f);
    TEST_ASSERT_NEAR(out.pitch_target_deg, 3.0f, 1e-4f);
    TEST_ASSERT_NEAR(out.yaw_speed_ff_rad_s, 0.0f, 1e-6f);

    /* 2. 新帧 frame_id=11 到达：跨 0/360 多圈映射 710 + (+15 - (-10)) = 735 deg */
    fb.now_ms = 2010u;
    VisionControllerStep(&ctrl, &fb, &frame, 11u, 2008u, &ev, &out);
    assert(out.tracking_valid == 1u);
    TEST_ASSERT_NEAR(out.yaw_target_deg, 735.0f, 1e-4f);
    TEST_ASSERT_NEAR(out.pitch_target_deg, 6.0f, 1e-4f);
    TEST_ASSERT_NEAR(out.yaw_speed_ff_rad_s, 60.0f * TEST_DEG_TO_RAD, 1e-4f);
    TEST_ASSERT_NEAR(out.yaw_acc_ff_rad_s2, 120.0f * TEST_DEG_TO_RAD, 1e-4f);
    TEST_ASSERT_NEAR(out.pitch_speed_ff_rad_s, 20.0f * TEST_DEG_TO_RAD, 1e-4f);
    /* 历史 fire_event.sequence=5 不得补射 */
    assert(out.fire_edge_trigger == 0u);

    /* 3. 跨 ±180deg 大角度单帧限幅：当前 -10deg，目标 -175deg -> 最短差 -165deg -> 限幅 -90deg -> 620deg */
    frame.yaw = -175.0f;
    fb.now_ms = 2015u;
    VisionControllerStep(&ctrl, &fb, &frame, 12u, 2014u, &ev, &out);
    assert(out.tracking_valid == 1u);
    TEST_ASSERT_NEAR(out.yaw_target_deg, 620.0f, 1e-4f);

    /* 4. Pitch 触及 +15deg 软限位：向外前馈清零，向内返回前馈保留 */
    frame.yaw = -10.0f;
    frame.pitch = 25.0f;
    frame.pitch_vel = 30.0f;
    frame.pitch_acc = 60.0f;
    fb.current_pitch_deg = 15.0f;
    fb.now_ms = 2020u;
    VisionControllerStep(&ctrl, &fb, &frame, 13u, 2019u, &ev, &out);
    TEST_ASSERT_NEAR(out.pitch_target_deg, 15.0f, 1e-4f);
    TEST_ASSERT_NEAR(out.pitch_speed_ff_rad_s, 0.0f, 1e-6f);
    TEST_ASSERT_NEAR(out.pitch_acc_ff_rad_s2, 0.0f, 1e-6f);

    frame.pitch = 10.0f;
    frame.pitch_vel = -30.0f;
    frame.pitch_acc = -60.0f;
    fb.now_ms = 2025u;
    VisionControllerStep(&ctrl, &fb, &frame, 14u, 2024u, &ev, &out);
    TEST_ASSERT_NEAR(out.pitch_target_deg, 10.0f, 1e-4f);
    TEST_ASSERT_NEAR(out.pitch_speed_ff_rad_s, -30.0f * TEST_DEG_TO_RAD, 1e-4f);
    TEST_ASSERT_NEAR(out.pitch_acc_ff_rad_s2, -60.0f * TEST_DEG_TO_RAD, 1e-4f);

    /* 5. 开火边沿事件（sequence=6 仅触发单周期脉冲） */
    frame.mode = VISION_RX_MODE_CONTROL_AND_FIRE;
    ev.sequence = 6u;
    ev.rx_tick_ms = 2029u;
    fb.now_ms = 2030u;
    VisionControllerStep(&ctrl, &fb, &frame, 15u, 2029u, &ev, &out);
    assert(out.fire_edge_trigger == 1u);
    assert(out.fire_active == 1u);
    fb.now_ms = 2035u;
    VisionControllerStep(&ctrl, &fb, &frame, 15u, 2029u, &ev, &out);
    assert(out.fire_edge_trigger == 0u); /* 同一序号不重复触发 */

    /* 6. 超过 50ms 帧超时：冻结在丢失瞬间姿态，清前馈并禁火 */
    fb.current_yaw_total_deg = 708.0f;
    fb.current_pitch_deg = 9.5f;
    fb.now_ms = 2090u; /* 2090 - 2029 = 61 > 50ms */
    VisionControllerStep(&ctrl, &fb, &frame, 15u, 2029u, &ev, &out);
    assert(out.tracking_valid == 0u);
    assert(out.fire_active == 0u && out.fire_edge_trigger == 0u);
    TEST_ASSERT_NEAR(out.yaw_target_deg, 708.0f, 1e-4f);
    TEST_ASSERT_NEAR(out.pitch_target_deg, 9.5f, 1e-4f);
    TEST_ASSERT_NEAR(out.yaw_speed_ff_rad_s, 0.0f, 1e-6f);

    /* 7. 折叠态失能 (allow_control=0) 期间出现新开火事件 sequence=7，恢复后不得补射 */
    fb.allow_control = 0u;
    ev.sequence = 7u;
    ev.rx_tick_ms = 2095u;
    fb.now_ms = 2096u;
    VisionControllerStep(&ctrl, &fb, &frame, 16u, 2095u, &ev, &out);
    assert(out.tracking_valid == 0u && out.friction_on == 0u);
    assert(out.fire_active == 0u && out.fire_edge_trigger == 0u);

    fb.allow_control = 1u;
    fb.now_ms = 2100u;
    VisionControllerStep(&ctrl, &fb, &frame, 16u, 2095u, &ev, &out); /* 重新切入首帧门控 */
    assert(out.tracking_valid == 0u && out.fire_edge_trigger == 0u);
    fb.now_ms = 2105u;
    VisionControllerStep(&ctrl, &fb, &frame, 17u, 2104u, &ev, &out); /* 仍为旧 sequence=7 */
    assert(out.tracking_valid == 1u && out.fire_edge_trigger == 0u);

    /* 7.1 独立审查回归：本体 IMU 反馈出现 NaN/Inf 时必须阻断跟踪与开火，且极大角度 O(1) 不死循环 */
    fb.allow_control = 1u;
    fb.current_yaw_single_deg = NAN;
    frame.mode = VISION_RX_MODE_CONTROL_AND_FIRE;
    ev.sequence = 8u;
    ev.rx_tick_ms = 2109u;
    fb.now_ms = 2110u;
    VisionControllerStep(&ctrl, &fb, &frame, 18u, 2109u, &ev, &out);
    assert(out.tracking_valid == 0u);
    assert(out.fire_active == 0u && out.fire_edge_trigger == 0u);
    TEST_ASSERT_NEAR(out.yaw_speed_ff_rad_s, 0.0f, 1e-6f);

    fb.current_yaw_single_deg = 1.0e12f;
    frame.yaw = -1.0e12f;
    fb.now_ms = 2112u;
    VisionControllerStep(&ctrl, &fb, &frame, 19u, 2111u, &ev, &out);
    assert(out.tracking_valid == 1u);
    assert(isfinite(out.yaw_target_deg));
    fb.current_yaw_single_deg = -10.0f;

    /* 8. 端到端一站式接口：经 USB 字节流喂帧 -> VisionControllerUpdateFromMaster */
    {
        Vision_Controller_Config_s burst_cfg = VisionControllerDefaultConfig();
        burst_cfg.fire_policy = VISION_FIRE_POLICY_MODE12_BURST;
        VisionControllerInit(&ctrl, &burst_cfg);

        uint8_t rx_wire[29];
        test_tick_ms = 3000u;
        build_sp_rx_frame(rx_wire, VISION_RX_MODE_CONTROL,
                          20.0f * TEST_DEG_TO_RAD, 15.0f * TEST_DEG_TO_RAD, 0.0f,
                          -4.0f * TEST_DEG_TO_RAD, 0.0f, 0.0f);
        mock_usb_feed(rx_wire, 29u);

        Vision_Gimbal_Feedback_s e2e_fb = {
            .now_ms = 3002u,
            .allow_control = 1u,
            .vision_online = 1u,
            .current_yaw_single_deg = 10.0f,
            .current_yaw_total_deg = 370.0f,
            .current_pitch_deg = 0.0f,
        };
        /* 首周期同步当前 frame_id */
        VisionControllerUpdateFromMaster(&ctrl, &e2e_fb, &out);
        assert(out.tracking_valid == 0u);

        /* 下一帧到达后一站式输出多圈角 370 + (20 - 10) = 380deg 与 mode12 连发 */
        test_tick_ms = 3008u;
        mock_usb_feed(rx_wire, 29u);
        e2e_fb.now_ms = 3010u;
        VisionControllerUpdateFromMaster(&ctrl, &e2e_fb, &out);
        assert(out.tracking_valid == 1u);
        TEST_ASSERT_NEAR(out.yaw_target_deg, 380.0f, 1e-4f);
        TEST_ASSERT_NEAR(out.pitch_target_deg, -4.0f, 1e-4f);
        TEST_ASSERT_NEAR(out.yaw_speed_ff_rad_s, 15.0f * TEST_DEG_TO_RAD, 1e-4f);
        assert(out.fire_active == 1u);
    }
    (void)0;
}

static void test_vision_yaw_error_fire_gate(void)
{
    VisionControllerInstance ctrl;
    Vision_Controller_Config_s cfg = VisionControllerDefaultConfig();
    cfg.fire_policy = VISION_FIRE_POLICY_MODE2_LEVEL;
    cfg.yaw_fire_inhibit_deg = 2.0f;
    cfg.yaw_fire_resume_deg = 1.5f;
    VisionControllerInit(&ctrl, &cfg);

    Vision_Gimbal_Feedback_s fb = {
        .now_ms = 4000u,
        .allow_control = 1u,
        .vision_online = 1u,
        .current_yaw_single_deg = 10.0f,
        .current_yaw_total_deg = 10.0f,
        .current_pitch_deg = 0.0f,
    };
    Vision_Recv_Data_s frame = {
        .mode = VISION_RX_MODE_CONTROL_AND_FIRE,
        .yaw = 11.8f, /* 初始偏差 +1.8 deg <= 2.0 deg */
        .pitch = 10.0f, /* Pitch 偏差 10 deg 不应拦截开火 */
    };
    Vision_Fire_Event_s ev = {.sequence = 1u, .rx_tick_ms = 3995u};
    Vision_Ctrl_Output_s out;

    /* 首次进入同步基线 */
    VisionControllerStep(&ctrl, &fb, &frame, 100u, 3995u, &ev, &out);
    assert(out.tracking_valid == 0u && out.fire_active == 0u);

    /* 1. 偏差 1.8 deg <= 2.0 deg，即使 Pitch 偏差 10 deg 仍允许开火 */
    fb.now_ms = 4005u;
    VisionControllerStep(&ctrl, &fb, &frame, 101u, 4004u, &ev, &out);
    assert(out.tracking_valid == 1u && out.fire_active == 1u);

    /* 2. 目标切板跳变至偏差 +2.1 deg > 2.0 deg：立即禁火，但仍持续跟踪目标 */
    frame.yaw = 12.1f;
    ev.sequence = 2u;
    ev.rx_tick_ms = 4009u;
    fb.now_ms = 4010u;
    VisionControllerStep(&ctrl, &fb, &frame, 102u, 4009u, &ev, &out);
    assert(out.tracking_valid == 1u);
    TEST_ASSERT_NEAR(out.yaw_target_deg, 12.1f, 1e-4f);
    assert(out.fire_active == 0u && out.fire_edge_trigger == 0u);

    /* 3. 追赶回落到 +1.8 deg（处于 (1.5, 2.0] 迟滞带内）：保持禁火防抖 */
    frame.yaw = 11.8f;
    fb.now_ms = 4015u;
    VisionControllerStep(&ctrl, &fb, &frame, 103u, 4014u, &ev, &out);
    assert(out.tracking_valid == 1u && out.fire_active == 0u);

    /* 4. 追赶进入 <= 1.5 deg：恢复允许开火，且不得补射被拦截的历史上升沿事件 sequence=2 */
    frame.yaw = 11.5f;
    fb.now_ms = 4020u;
    VisionControllerStep(&ctrl, &fb, &frame, 104u, 4019u, &ev, &out);
    assert(out.tracking_valid == 1u && out.fire_active == 1u);
    assert(out.fire_edge_trigger == 0u);

    /* 5. 跨 ±180 deg 最短角差验证：当前 +179.0，目标 -178.5（实际差 +2.5 deg > 2.0）禁火；目标 -179.6（差 +1.4 <= 1.5）恢复 */
    fb.current_yaw_single_deg = 179.0f;
    fb.current_yaw_total_deg = 179.0f;
    frame.yaw = -178.5f;
    fb.now_ms = 4025u;
    VisionControllerStep(&ctrl, &fb, &frame, 105u, 4024u, &ev, &out);
    assert(out.tracking_valid == 1u && out.fire_active == 0u);

    frame.yaw = -179.6f;
    fb.now_ms = 4030u;
    VisionControllerStep(&ctrl, &fb, &frame, 106u, 4029u, &ev, &out);
    assert(out.tracking_valid == 1u && out.fire_active == 1u);

    /* 6. 禁火锁存态下退出再重入自瞄，必须复位迟滞锁存（重入后 1.8 deg 可直接开火） */
    fb.current_yaw_single_deg = 10.0f;
    fb.current_yaw_total_deg = 10.0f;
    frame.yaw = 13.0f;
    fb.now_ms = 4035u;
    VisionControllerStep(&ctrl, &fb, &frame, 107u, 4034u, &ev, &out);
    assert(out.fire_active == 0u);

    fb.allow_control = 0u;
    fb.now_ms = 4040u;
    VisionControllerStep(&ctrl, &fb, &frame, 107u, 4034u, &ev, &out);

    fb.allow_control = 1u;
    frame.yaw = 11.8f;
    fb.now_ms = 4045u;
    VisionControllerStep(&ctrl, &fb, &frame, 107u, 4034u, &ev, &out);
    fb.now_ms = 4050u;
    VisionControllerStep(&ctrl, &fb, &frame, 108u, 4049u, &ev, &out);
    assert(out.tracking_valid == 1u && out.fire_active == 1u);

    /* 7. 参数容错：resume > inhibit 时自动钳位到 inhibit，不死锁 */
    cfg.yaw_fire_inhibit_deg = 1.0f;
    cfg.yaw_fire_resume_deg = 2.5f;
    VisionControllerInit(&ctrl, &cfg);
    fb.now_ms = 4100u;
    VisionControllerStep(&ctrl, &fb, &frame, 108u, 4095u, &ev, &out);
    frame.yaw = 11.5f; /* 1.5 > 1.0 禁火 */
    fb.now_ms = 4105u;
    VisionControllerStep(&ctrl, &fb, &frame, 109u, 4104u, &ev, &out);
    assert(out.fire_active == 0u);
    frame.yaw = 10.9f; /* 0.9 <= 1.0 必须恢复 */
    fb.now_ms = 4110u;
    VisionControllerStep(&ctrl, &fb, &frame, 110u, 4109u, &ev, &out);
    assert(out.fire_active == 1u);
}

int main(void)
{
    test_vision_crc16();
    test_gimbal_frame_transform();
    test_master_process_sp_protocol();
    test_vision_controller();
    test_vision_yaw_error_fire_gate();
    printf("PASS vision_isolated (all tasks)\n");
    return 0;
}
