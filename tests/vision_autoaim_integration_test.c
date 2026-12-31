/* 完整自瞄移植集成测试：验证真实 robot_cmd.c + gimbal.c + dmmotor.c + master_process.c + vision_controller.c + vision_telemetry.c */
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp_usart.h"
#include "bsp_usb.h"
#include "crc_ref.h"
#include "robot_def.h"
#include "vision_crc.h"
#include "vision_controller.h"
#include "vision_telemetry.h"

#include "../application/cmd/robot_cmd.c"
#include "../application/gimbal/gimbal.c"
#include "../modules/motor/DMmotor/dmmotor.c"

UART_HandleTypeDef huart1, huart5, huart7 = {.gState = HAL_UART_STATE_READY}, huart9;
CAN_HandleTypeDef hcan1, hcan2, hcan3;

static uint32_t now_ms;
static CANBusStatus bus;
static uint8_t can_ready = 1u;
static attitude_t imu;
static float imu_q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static uint8_t imu_online = 1u, imu_ready = 1u;

static USARTInstance remote_rx, vtx_rx;
static void (*remote_cbk)(void);
static void (*vtx_cbk)(void);

static uint8_t usb_rx_buf[2048];
static USB_Init_Config_s usb_cfg;
static uint8_t usb_tx_last[64];
static uint16_t usb_tx_last_len;
static uint32_t usb_tx_cnt;

static uint32_t uart7_tx_cnt;
static uint16_t uart7_last_len;
static uint8_t uart7_last_frame[VISION_TELEMETRY_FRAME_SIZE];

static Publisher_t *shoot_test_pub;

#define NEAR(a, b, tol) assert(fabsf((a) - (b)) <= (tol))
#define DEG2RAD 0.01745329252f

#if VISION_TELEMETRY_MODE == VISION_TELEMETRY_MODE_YAW_DIAG || \
    VISION_TELEMETRY_MODE == VISION_TELEMETRY_MODE_FIRE_DIAG
static float read_le_f32(const uint8_t *buf)
{
    float v = 0.0f;
    memcpy(&v, buf, sizeof(v));
    return v;
}
#endif

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return 0u; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t value) { (void)value; }
float DWT_GetDeltaT(uint32_t *count) { *count = now_ms; return 0.005f; }
float DWT_GetTimeline_ms(void) { return (float)now_ms; }
void DWT_Delay(float seconds) { (void)seconds; }

attitude_t *INS_GetData(void) { return &imu; }
uint8_t INS_IsReady(void) { return imu_ready; }
uint8_t INS_IsFeedbackValid(void) { return imu_online; }
uint8_t INS_GetQuaternionSnapshot(float q_out[4], float gyro_out[3])
{
    if (q_out != NULL)
        memcpy(q_out, imu_q, sizeof(imu_q));
    if (gyro_out != NULL)
        memcpy(gyro_out, imu.Gyro, sizeof(imu.Gyro));
    return imu_online;
}
uint8_t INS_GetFullSnapshot(attitude_t *att_out, float q_out[4])
{
    if (att_out != NULL)
        *att_out = imu;
    if (q_out != NULL)
        memcpy(q_out, imu_q, sizeof(imu_q));
    return imu_online;
}

void CANServiceTask(void) {}
uint8_t CANIsReady(const CANInstance *can) { return can != NULL && can_ready; }
const CANBusStatus *CANGetBusStatus(CANInstance *can) { (void)can; return &bus; }
void CANSetDLC(CANInstance *can, uint8_t length) { can->txconf.DLC = length; }
void CANSetLinkOnline(const CANInstance *can, uint8_t online) { (void)can; (void)online; }

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    CANInstance *can = calloc(1, sizeof(*can));
    can->id = config->id;
    can->can_handle = config->can_handle;
    can->tx_id = config->tx_id;
    can->rx_id = config->rx_id;
    can->can_module_callback = config->can_module_callback;
    can->txconf.DLC = 8;
    return can;
}

uint8_t CANTransmit(CANInstance *can, float timeout) { (void)can; (void)timeout; return 1u; }
void USARTSetBaudRate(UART_HandleTypeDef *usart_handle, uint32_t baud_rate) { (void)usart_handle; (void)baud_rate; }
void USARTServiceInit(USARTInstance *instance) { (void)instance; }

USARTInstance *USARTRegister(USART_Init_Config_s *config)
{
    if (config->usart_handle == &huart1)
    {
        vtx_cbk = config->module_callback;
        vtx_rx.recv_buff_size = config->recv_buff_size;
        return &vtx_rx;
    }
    remote_cbk = config->module_callback;
    remote_rx.recv_buff_size = config->recv_buff_size;
    return &remote_rx;
}

int HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t length)
{
    if (uart == &huart7)
    {
        uart7_tx_cnt++;
        uart7_last_len = length;
        if (length <= sizeof(uart7_last_frame))
            memcpy(uart7_last_frame, data, length);
    }
    return 0;
}

uint8_t *USBInit(USB_Init_Config_s conf)
{
    usb_cfg = conf;
    memset(usb_rx_buf, 0, sizeof(usb_rx_buf));
    return usb_rx_buf;
}

uint8_t USBTransmit(uint8_t *buffer, uint16_t len)
{
    if (len <= sizeof(usb_tx_last))
        memcpy(usb_tx_last, buffer, len);
    usb_tx_last_len = len;
    usb_tx_cnt++;
    if (usb_cfg.tx_cbk != NULL)
        usb_cfg.tx_cbk(len);
    return USBD_OK;
}

static void feed_dbus(uint8_t sw_l, uint8_t sw_r, int16_t ch0, int16_t ch1, int16_t ch2, int16_t ch3, int16_t dial)
{
    uint16_t c0 = (uint16_t)(ch0 + 1024), c1 = (uint16_t)(ch1 + 1024);
    uint16_t c2 = (uint16_t)(ch2 + 1024), c3 = (uint16_t)(ch3 + 1024);
    uint16_t c4 = (uint16_t)(dial + 1024);
    uint8_t *b = remote_rx.recv_buff;
    memset(b, 0, 18u);
    b[0] = (uint8_t)(c0 & 0xFFu);
    b[1] = (uint8_t)(((c0 >> 8) & 0x07u) | ((c1 << 3) & 0xF8u));
    b[2] = (uint8_t)(((c1 >> 5) & 0x3Fu) | ((c2 << 6) & 0xC0u));
    b[3] = (uint8_t)((c2 >> 2) & 0xFFu);
    b[4] = (uint8_t)(((c2 >> 10) & 0x01u) | ((c3 << 1) & 0xFEu));
    b[5] = (uint8_t)(((c3 >> 7) & 0x0Fu) | ((sw_r & 0x03u) << 4) | ((sw_l & 0x03u) << 6));
    b[16] = (uint8_t)(c4 & 0xFFu);
    b[17] = (uint8_t)((c4 >> 8) & 0x07u);
    remote_rx.recv_len = 18u;
    if (remote_cbk != NULL)
        remote_cbk();
}

static void feed_vt02(int16_t mx, int16_t my, uint8_t pl, uint8_t pr, uint16_t keys)
{
    uint8_t f[21];
    memset(f, 0, sizeof(f));
    f[0] = 0xA5u;
    f[1] = 12u;
    f[2] = 0u;
    f[3] = 0u;
    Append_CRC8_Check_Sum(f, 5u);
    f[5] = 0x04u;
    f[6] = 0x03u;
    memcpy(f + 7u, &mx, 2u);
    memcpy(f + 9u, &my, 2u);
    f[13] = pl;
    f[14] = pr;
    memcpy(f + 15u, &keys, 2u);
    Append_CRC16_Check_Sum(f, 21u);
    memcpy(vtx_rx.recv_buff, f, 21u);
    vtx_rx.recv_len = 21u;
    if (vtx_cbk != NULL)
        vtx_cbk();
}

static void feed_dm(DMMotorInstance *m, float pos, float vel, uint8_t state)
{
    uint16_t p_int = (uint16_t)((pos - DM_P_MIN) * 65535.0f / (DM_P_MAX - DM_P_MIN));
    uint16_t v_int = (uint16_t)((vel - DM_V_MIN) * 4095.0f / (DM_V_MAX - DM_V_MIN));
    uint16_t t_int = 2048u;
    uint8_t *rx = m->motor_can_instace->rx_buff;
    rx[0] = (uint8_t)((state << 4) | (m->motor_can_instace->tx_id & 0x0Fu));
    rx[1] = (uint8_t)(p_int >> 8);
    rx[2] = (uint8_t)(p_int & 0xFFu);
    rx[3] = (uint8_t)(v_int >> 4);
    rx[4] = (uint8_t)(((v_int & 0x0Fu) << 4) | ((t_int >> 8) & 0x0Fu));
    rx[5] = (uint8_t)(t_int & 0xFFu);
    rx[6] = 25u;
    rx[7] = 25u;
    m->motor_can_instace->rx_len = 8u;
    m->motor_can_instace->can_module_callback(m->motor_can_instace);
}

static void feed_sp_vision(uint8_t mode, float yaw_deg, float yaw_vel_deg, float yaw_acc_deg,
                           float pitch_deg, float pitch_vel_deg, float pitch_acc_deg)
{
    uint8_t f[29];
    memset(f, 0, sizeof(f));
    f[0] = VISION_SP_HEAD_0;
    f[1] = VISION_SP_HEAD_1;
    f[2] = mode;
    float vals[6] = {
        yaw_deg * DEG2RAD, yaw_vel_deg * DEG2RAD, yaw_acc_deg * DEG2RAD,
        pitch_deg * DEG2RAD, pitch_vel_deg * DEG2RAD, pitch_acc_deg * DEG2RAD,
    };
    for (int i = 0; i < 6; ++i)
        memcpy(f + 3u + (size_t)i * 4u, &vals[i], 4u);
    Vision_Append_CRC16_Check_Sum(f, 29u);
    assert(usb_cfg.rx_cbk != NULL);
    memcpy(usb_rx_buf, f, 29u);
    usb_cfg.rx_cbk(29u);
}

static void tick_all(float lower_pos, bool send_rc, uint8_t sw_l, uint8_t sw_r, int16_t dial,
                     bool send_vtx, uint8_t vtx_pl, uint8_t vtx_pr, uint16_t vtx_keys)
{
    now_ms += 5u;
    if ((now_ms % 10u) == 0u)
        DaemonTask();

    feed_dm(yaw_motor, 0.0f, 0.0f, 1u);
    feed_dm(upper_pitch_motor, 0.0f, 0.0f, 1u);
    feed_dm(lower_pitch_motor, lower_pos, 0.0f, 1u);

    Shoot_Upload_Data_s sf = {0};
    PubPushMessage(shoot_test_pub, &sf);

    if (send_rc)
        feed_dbus(sw_l, sw_r, 0, 0, 0, 0, dial);
    if (send_vtx)
        feed_vt02(0, 0, vtx_pl, vtx_pr, vtx_keys);

    GimbalTask();
    RobotCMDTask();
    GimbalTask();
}

int main(void)
{
    imu.Accel[2] = 9.81f;
    shoot_test_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    GimbalInit();
    RobotCMDInit();

    /* 1. 急停态（遥控与图传均离线）下：
     *    - 下 Pitch 从 0.10 rad 进入展开安全窗：首周期必须锁存在当前位 (0.10 rad) 零跳变，随后温和斜坡逼近 0.0 rad；
     *    - Yaw / 上 Pitch 零力矩；
     *    - USB 持续发 43B 合法 SP 帧，UART7 每 4 周期发 68B JustFloat 采数帧。 */
    uint32_t usb_before = usb_tx_cnt;
    uint32_t u7_before = uart7_tx_cnt;
    tick_all(0.10f, false, RC_SW_DOWN, RC_SW_UP, 0, false, 0, 0, 0);
    assert(yaw_motor->stop_flag == MOTOR_STOP);
    assert(upper_pitch_motor->stop_flag == MOTOR_STOP);
    assert(lower_pitch_motor->stop_flag == MOTOR_ENALBED);
    NEAR(lower_pitch_motor->mit_config.position_des, 0.10f, 2e-3f);
    NEAR(lower_pitch_motor->mit_config.kp, GIMBAL_LOWER_PITCH_MIT_KP, 1e-4f);
    for (int i = 0; i < 3; ++i)
        tick_all(0.10f, false, RC_SW_DOWN, RC_SW_UP, 0, false, 0, 0, 0);
    assert(lower_pitch_motor->mit_config.position_des < 0.099f);
    assert(lower_pitch_motor->mit_config.position_des > 0.080f);
    assert(usb_tx_cnt >= usb_before + 4u && usb_tx_last_len == 43u);
    assert(Vision_Verify_CRC16_Check_Sum(usb_tx_last, 43u) == 1u);
#if VISION_TELEMETRY_MODE == VISION_TELEMETRY_MODE_YAW_DIAG || \
    VISION_TELEMETRY_MODE == VISION_TELEMETRY_MODE_FIRE_DIAG
    assert(uart7_tx_cnt == u7_before + 2u && uart7_last_len == 68u);
#else
    assert(uart7_tx_cnt == u7_before + 1u && uart7_last_len == 68u);
#endif
    assert(uart7_last_frame[64] == 0x00u && uart7_last_frame[67] == 0x7Fu);

    /* 持续 100 周期 (500ms) 后温和斜坡最终平滑收敛到 0.0 rad */
    for (int i = 0; i < 100; ++i)
        tick_all(0.05f, false, RC_SW_DOWN, RC_SW_UP, 0, false, 0, 0, 0);
    NEAR(lower_pitch_motor->mit_config.position_des, GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD, 1e-4f);

    /* 1.1 急停态滞回与防甩保护：
     *     - 保持中扰动到 0.20 rad (介于进入窗 0.12 与退出窗 0.25 之间) 仍保持；
     *     - 越过退出窗 0.28 rad 立即停机；停机后再回到 0.20 rad (>进入窗 0.12) 不得新进入保持；
     *     - 驱动器故障码(state=8)、CAN Bus-Off、CAN 未就绪、position=NaN 与 action_fault_flags!=NONE 均强制零力矩。 */
    tick_all(0.20f, false, RC_SW_DOWN, RC_SW_UP, 0, false, 0, 0, 0);
    assert(lower_pitch_motor->stop_flag == MOTOR_ENALBED);
    tick_all(0.28f, false, RC_SW_DOWN, RC_SW_UP, 0, false, 0, 0, 0);
    assert(lower_pitch_motor->stop_flag == MOTOR_STOP);
    tick_all(0.20f, false, RC_SW_DOWN, RC_SW_UP, 0, false, 0, 0, 0);
    assert(lower_pitch_motor->stop_flag == MOTOR_STOP);

    /* 手工托直立上电初始 state=0 且在进入窗内可安全请求撑住 */
    feed_dm(lower_pitch_motor, 0.0f, 0.0f, 0u);
    GimbalTask();
    assert(lower_pitch_motor->stop_flag == MOTOR_ENALBED);
    /* 驱动器故障码 state=8 强制停机 */
    feed_dm(lower_pitch_motor, 0.0f, 0.0f, 8u);
    GimbalTask();
    assert(lower_pitch_motor->stop_flag == MOTOR_STOP);
    /* CAN Bus-Off 立刻停机（不等 daemon 超时） */
    tick_all(0.0f, false, RC_SW_DOWN, RC_SW_UP, 0, false, 0, 0, 0);
    assert(lower_pitch_motor->stop_flag == MOTOR_ENALBED);
    bus.bus_off_count++;
    GimbalTask();
    assert(lower_pitch_motor->stop_flag == MOTOR_STOP);
    /* CAN 恢复并收到新鲜反馈后恢复保持，随后检验 position=NaN 与 action_fault 强制停机 */
    tick_all(0.0f, false, RC_SW_DOWN, RC_SW_UP, 0, false, 0, 0, 0);
    assert(lower_pitch_motor->stop_flag == MOTOR_ENALBED);
    lower_pitch_motor->measure.position = NAN;
    GimbalTask();
    assert(lower_pitch_motor->stop_flag == MOTOR_STOP);
    tick_all(0.0f, false, RC_SW_DOWN, RC_SW_UP, 0, false, 0, 0, 0);
    assert(lower_pitch_motor->stop_flag == MOTOR_ENALBED);
    can_ready = 0u;
    GimbalTask();
    assert(lower_pitch_motor->stop_flag == MOTOR_STOP);
    can_ready = 1u;
    tick_all(0.0f, false, RC_SW_DOWN, RC_SW_UP, 0, false, 0, 0, 0);
    assert(lower_pitch_motor->stop_flag == MOTOR_ENALBED);
    gimbal_cmd_recv.gimbal_mode = GIMBAL_IMU_MODE;
    gimbal_feedback_data.action_fault_flags = GIMBAL_ACTION_FAULT_TIMEOUT;
    GimbalTask();
    assert(gimbal_feedback_data.action_fault_flags == GIMBAL_ACTION_FAULT_TIMEOUT);
    assert(lower_pitch_motor->stop_flag == MOTOR_STOP);
    gimbal_cmd_recv.gimbal_mode = GIMBAL_ZERO_FORCE;
    gimbal_feedback_data.action_fault_flags = GIMBAL_ACTION_FAULT_NONE;

    /* 2. 遥控器正常解锁（左拨杆下档也固定为展开态，不折叠），走完 3 步稳定门控 (>300ms) 进入 GIMBAL_DEPLOYED */
    for (int i = 0; i < 80; ++i)
        tick_all(0.0f, true, RC_SW_DOWN, RC_SW_UP, 0, false, 0, 0, 0);
    assert(gimbal_cmd_send.request_mode == GIMBAL_REQUEST_DEPLOY);
    assert(gimbal_fetch_data.fold_state == GIMBAL_DEPLOYED);

    /* 3. 遥控器左上档 = 展开态 + 自瞄全自动开火（无图传） */
    imu.Yaw = 10.0f;
    imu.YawTotalAngle = 370.0f;
    imu.Pitch = 0.0f;
    /* 未收到视觉帧前：摩擦轮关闭、拨盘停止 */
    tick_all(0.0f, true, RC_SW_UP, RC_SW_MID, 0, false, 0, 0, 0);
    assert(shoot_cmd_send.friction_mode == FRICTION_OFF);
    assert(shoot_cmd_send.load_mode == LOAD_STOP);

    /* 收到视觉 mode=1（跟踪不开火）：摩擦轮自动预转、拨盘停止、Yaw/Pitch 目标与前馈注入 */
    feed_sp_vision(VISION_RX_MODE_CONTROL, 25.0f, 60.0f, 100.0f, -6.0f, -20.0f, 0.0f);
    tick_all(0.0f, true, RC_SW_UP, RC_SW_MID, 0, false, 0, 0, 0);
    feed_sp_vision(VISION_RX_MODE_CONTROL, 25.0f, 60.0f, 100.0f, -6.0f, -20.0f, 0.0f);
    tick_all(0.0f, true, RC_SW_UP, RC_SW_MID, 0, false, 0, 0, 0);
    assert(shoot_cmd_send.friction_mode == FRICTION_ON);
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
    NEAR(gimbal_cmd_send.yaw, 385.0f, 1e-2f);
    NEAR(gimbal_cmd_send.pitch, -6.0f, 1e-2f);
    NEAR(yaw_speed_feedforward, 60.0f * DEG2RAD, 1e-2f);
    assert(yaw_torque_feedforward > 0.1f);

    /* 收到视觉 mode=2（跟踪并开火）但 Yaw 误差 15 deg > 1.5 deg：
     * 下位机误差门控必须拦截开火（LOAD_STOP，vis_flags 不含 fire_active），但摩擦轮保持预转且云台继续追赶目标。 */
    feed_sp_vision(VISION_RX_MODE_CONTROL_AND_FIRE, 25.0f, 60.0f, 0.0f, -6.0f, 0.0f, 0.0f);
    tick_all(0.0f, true, RC_SW_UP, RC_SW_MID, 0, false, 0, 0, 0);
    tick_all(0.0f, true, RC_SW_UP, RC_SW_MID, 0, false, 0, 0, 0);
    assert(shoot_cmd_send.friction_mode == FRICTION_ON);
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
#if VISION_TELEMETRY_MODE == VISION_TELEMETRY_MODE_FIRE_DIAG
    /* 门控拦截态遥测：ch6 原始 rx_mode==2，但 ch7 fire_active=0 (vis_flags=7)、ch9 load_mode=LOAD_STOP */
    NEAR(read_le_f32(uart7_last_frame + 4u), 385.0f, 1e-2f);             /* ch2 yaw_target */
    NEAR(read_le_f32(uart7_last_frame + 8u), 370.0f, 1e-2f);             /* ch3 yaw_actual */
    NEAR(read_le_f32(uart7_last_frame + 12u), 15.0f, 1e-2f);             /* ch4 yaw_err */
    NEAR(read_le_f32(uart7_last_frame + 20u), 2.0f, 1e-4f);              /* ch6 rx_mode == 2 */
    NEAR(read_le_f32(uart7_last_frame + 24u), 7.0f, 1e-4f);              /* ch7 vis_flags: online|aim|track, fire=0 */
    NEAR(read_le_f32(uart7_last_frame + 28u), 14.0f, 1e-4f);             /* ch8 ctrl: rc|rc_vis|ready */
    NEAR(read_le_f32(uart7_last_frame + 32u), (float)LOAD_STOP, 1e-4f);  /* ch9 load_mode */
#endif

    /* 云台追赶至误差 +1.2 deg（处于 (1.0, 1.5] 迟滞带）：保持禁火 */
    imu.Yaw = 23.8f;
    imu.YawTotalAngle = 383.8f;
    feed_sp_vision(VISION_RX_MODE_CONTROL_AND_FIRE, 25.0f, 60.0f, 0.0f, -6.0f, 0.0f, 0.0f);
    tick_all(0.0f, true, RC_SW_UP, RC_SW_MID, 0, false, 0, 0, 0);
    assert(shoot_cmd_send.load_mode == LOAD_STOP);

    /* 云台追赶至误差 +0.9 deg (<= 1.0 deg)：恢复自动连发，按 VISION_AUTO_FIRE_DEFAULT_RATE 输出 */
    imu.Yaw = 24.1f;
    imu.YawTotalAngle = 384.1f;
    feed_sp_vision(VISION_RX_MODE_CONTROL_AND_FIRE, 25.0f, 60.0f, 0.0f, -6.0f, 0.0f, 0.0f);
    tick_all(0.0f, true, RC_SW_UP, RC_SW_MID, 0, false, 0, 0, 0);
    tick_all(0.0f, true, RC_SW_UP, RC_SW_MID, 0, false, 0, 0, 0);
    assert(shoot_cmd_send.friction_mode == FRICTION_ON);
    assert(shoot_cmd_send.load_mode == LOAD_BURSTFIRE);
#if VISION_TEST_BYPASS_HEAT_WHEN_INVALID
    NEAR(shoot_cmd_send.shoot_rate, VISION_AUTO_FIRE_DEFAULT_RATE, 1e-3f);
#else
    NEAR(shoot_cmd_send.shoot_rate, 0.0f, 1e-3f);
#endif
#if VISION_TELEMETRY_MODE == VISION_TELEMETRY_MODE_FIRE_DIAG
    /* 核验恢复开火后 100 Hz 火控与拨弹盘联合诊断帧 16 路内容 */
    NEAR(read_le_f32(uart7_last_frame + 4u), 385.0f, 1e-2f);             /* ch2 yaw_target */
    NEAR(read_le_f32(uart7_last_frame + 8u), 384.1f, 1e-2f);             /* ch3 yaw_actual */
    NEAR(read_le_f32(uart7_last_frame + 12u), 0.9f, 1e-2f);              /* ch4 yaw_err */
    NEAR(read_le_f32(uart7_last_frame + 20u), 2.0f, 1e-4f);              /* ch6 rx_mode == 2 */
    NEAR(read_le_f32(uart7_last_frame + 24u), 15.0f, 1e-4f);             /* ch7 vis_flags */
    NEAR(read_le_f32(uart7_last_frame + 28u), 14.0f, 1e-4f);             /* ch8 ctrl: rc|rc_vis|ready */
    NEAR(read_le_f32(uart7_last_frame + 32u), (float)LOAD_BURSTFIRE, 1e-4f); /* ch9 load_mode */
    assert(read_le_f32(uart7_last_frame + 60u) >= 5.0f);                 /* ch16 parse_ok_cnt */
#elif VISION_TELEMETRY_MODE == VISION_TELEMETRY_MODE_YAW_DIAG
    /* 核验 100 Hz 自瞄 Yaw 诊断帧 16 路内容 */
    NEAR(read_le_f32(uart7_last_frame + 4u), 385.0f, 1e-2f);             /* ch2 yaw_target */
    NEAR(read_le_f32(uart7_last_frame + 8u), 384.1f, 1e-2f);             /* ch3 yaw_actual */
    NEAR(read_le_f32(uart7_last_frame + 12u), 0.9f, 1e-2f);              /* ch4 yaw_err */
    NEAR(read_le_f32(uart7_last_frame + 20u), 60.0f * DEG2RAD, 1e-2f);   /* ch6 yaw_vel_ff */
    assert(read_le_f32(uart7_last_frame + 36u) > 0.1f);                  /* ch10 yaw_torque_ff */
    NEAR(read_le_f32(uart7_last_frame + 44u), 25.0f, 1e-2f);             /* ch12 rx_yaw */
    NEAR(read_le_f32(uart7_last_frame + 48u), 2.0f, 1e-4f);              /* ch13 rx_mode */
    NEAR(read_le_f32(uart7_last_frame + 52u), 15.0f, 1e-4f);             /* ch14 flags=online|aim|track|fire */
    assert(read_le_f32(uart7_last_frame + 60u) >= 5.0f);                 /* ch16 parse_ok_cnt */
#endif
    /* 刚恢复开火后若误差再次扩到 +1.6 deg (> 1.5 deg)，必须立即再次拦截 */
    imu.Yaw = 23.4f;
    imu.YawTotalAngle = 383.4f;
    feed_sp_vision(VISION_RX_MODE_CONTROL_AND_FIRE, 25.0f, 60.0f, 0.0f, -6.0f, 0.0f, 0.0f);
    tick_all(0.0f, true, RC_SW_UP, RC_SW_MID, 0, false, 0, 0, 0);
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
    /* 恢复基准 IMU 角度供后续 3.05 切板测试使用 */
    imu.Yaw = 10.0f;
    imu.YawTotalAngle = 370.0f;

    /* 3.05 切板大误差反向前馈防护 + Yaw 串级抑过冲参数检查（实机小陀螺问题回归）：
     *      - 提高内环刚度并收紧速度环积分限幅，消除切板回拉 +1.8 deg 积分惯性过冲；
     *      - 上位机 acc_ff 默认增益为 0，+35 rad/s^2 尖峰不得污染力矩前馈；
     *      - 当 |err| >= 2.0 deg（目标切板至 0.0 deg，err = -10 deg）而上位机发反向 +100 deg/s vel_ff 时，
     *        反向速度前馈必须被屏蔽，绝不产生正向倒车力矩；
     *      - 当进入平滑跟踪带 |err| < 2.0 deg（err = -1.0 deg）时，vel_ff 正常生效。 */
    assert(yaw_motor->angle_PID.Kp <= 0.32f);
    assert(yaw_motor->speed_PID.Kp >= 2.0f);
    assert(yaw_motor->speed_PID.IntegralLimit <= 0.6f);
    feed_sp_vision(VISION_RX_MODE_CONTROL, 0.0f, 100.0f, 2000.0f, -6.0f, 0.0f, 0.0f);
    tick_all(0.0f, true, RC_SW_UP, RC_SW_MID, 0, false, 0, 0, 0);
    NEAR(gimbal_vision_ff_send.yaw_acc_ff_rad_s2, 0.0f, 1e-5f);
    NEAR(yaw_speed_feedforward, 0.0f, 1e-5f);
    assert(yaw_torque_feedforward <= 1e-5f);

    feed_sp_vision(VISION_RX_MODE_CONTROL, 9.0f, 30.0f, 2000.0f, -6.0f, 0.0f, 0.0f); /* |err|=1.0deg < 2.0deg */
    tick_all(0.0f, true, RC_SW_UP, RC_SW_MID, 0, false, 0, 0, 0);
    NEAR(gimbal_vision_ff_send.yaw_acc_ff_rad_s2, 0.0f, 1e-5f);
    NEAR(yaw_speed_feedforward, 30.0f * DEG2RAD, 1e-3f);
    assert(yaw_torque_feedforward > 0.05f);

    /* 3.1 退出自瞄时必须同步重同步 Pitch 到当前 IMU.Pitch，防止残留旧视觉 Pitch 目标引发枪口阶跃；
     *     同时非自瞄展开态不得按实测 Gyro[2] 硬开关 ±0.13 N*m 注入正反馈力矩（防低摩擦角 4.3Hz 极限环自抖）。 */
    imu.Pitch = 2.5f;
    imu.Gyro[2] = 0.15f;
    tick_all(0.0f, true, RC_SW_MID, RC_SW_MID, 0, false, 0, 0, 0);
    NEAR(gimbal_cmd_send.pitch, 2.5f, 1e-3f);
    NEAR(yaw_torque_feedforward, 0.0f, 1e-5f);
    imu.Gyro[2] = -0.15f;
    tick_all(0.0f, true, RC_SW_MID, RC_SW_MID, 0, false, 0, 0, 0);
    NEAR(yaw_torque_feedforward, 0.0f, 1e-5f);
    imu.Gyro[2] = 0.0f;

    /* 4. 图传高优先级随时打断遥控器（即使遥控器在左中档，图传一上线立刻接管 WASD、键鼠与右键自瞄） */
    /* 先触发图传 Key_E 选定 LOAD_1_BULLET 并按左键+右键自瞄（大 Yaw 偏差 15 deg 下操作手左键仍不受自瞄误差门控拦截） */
    feed_sp_vision(VISION_RX_MODE_CONTROL_AND_FIRE, 25.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    tick_all(0.0f, true, RC_SW_MID, RC_SW_UP, 0, true, 1, 1, (uint16_t)(1u | (1u << 7))); /* W + E + L + R */
    assert(chassis_cmd_send.vx < -1000.0f); /* 图传 W 键生效 */
    assert(shoot_cmd_send.bullet_speed != BULLET_SPEED_NONE);
    assert(shoot_cmd_send.load_mode == LOAD_1_BULLET);
    /* 松开右键退出自瞄后前馈清零 */
    tick_all(0.0f, true, RC_SW_MID, RC_SW_UP, 0, true, 1, 0, (uint16_t)(1u | (1u << 7))); /* W + E + L */
    assert(yaw_speed_feedforward == 0.0f);  /* 图传未按右键时非自瞄，前馈清零 */
    assert(shoot_cmd_send.load_mode == LOAD_1_BULLET);

    /* 图传掉线切回遥控器中档后：必须无残留图传 bullet_speed 与 LOAD_1_BULLET */
    for (int i = 0; i < 35; ++i) /* 等待图传超时离线，持续喂遥控中档 */
        tick_all(0.0f, true, RC_SW_MID, RC_SW_UP, 0, false, 0, 0, 0);
    assert(!VtxControlIsOnline());
    assert(RemoteControlIsOnline());
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
    assert(shoot_cmd_send.bullet_speed == BULLET_SPEED_NONE);

    /* 即使 DBUS 遥控器离线，仅图传在线也能控制 */
    for (int i = 0; i < 35; ++i) /* 等待 DBUS daemon 超时离线，持续喂图传 */
        tick_all(0.0f, false, RC_SW_MID, RC_SW_UP, 0, true, 0, 0, 1u);
    assert(!RemoteControlIsOnline());
    assert(VtxControlIsOnline());
    assert(robot_state == ROBOT_READY);
    assert(chassis_cmd_send.vx < -1000.0f);

    /* 5. DBUS 拨轮急停拥有最高优先级且必须锁存：即使图传在线，DBUS dial > 300 强制急停；
     *    随后断开 DBUS（只剩图传在线）依然必须锁存保持 ROBOT_STOP，直到 DBUS 重新在线且 dial<=100 才解锁。 */
    tick_all(0.0f, true, RC_SW_MID, RC_SW_UP, 400, true, 0, 0, 1u);
    assert(robot_state == ROBOT_STOP);
    assert(chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE);
    assert(shoot_cmd_send.shoot_mode == SHOOT_OFF);
    assert(yaw_motor->stop_flag == MOTOR_STOP);
    assert(upper_pitch_motor->stop_flag == MOTOR_STOP);
    assert(lower_pitch_motor->stop_flag == MOTOR_ENALBED);

    for (int i = 0; i < 35; ++i) /* 模拟拍急停后直接关闭 DBUS 遥控器，图传仍持续发包 */
        tick_all(0.0f, false, RC_SW_MID, RC_SW_UP, 0, true, 0, 0, 1u);
    assert(!RemoteControlIsOnline());
    assert(VtxControlIsOnline());
    assert(robot_state == ROBOT_STOP);
    assert(chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE);

    /* DBUS 重新上线且拨轮归零 -> 解除急停锁存 */
    tick_all(0.0f, true, RC_SW_MID, RC_SW_UP, 0, true, 0, 0, 1u);
    assert(robot_state == ROBOT_READY);

    printf("PASS vision_autoaim_integration (all cases)\n");
    return 0;
}
