/**
 * @file master_process.c
 * @brief 同济 SP 固定帧视觉通信模块（支持 USB CDC VCP / UART DMA，带顺序锁与对齐安全保护）
 */
#include "master_process.h"
#include "vision_crc.h"
#include "daemon.h"
#include "bsp_log.h"
#include "general_def.h"
#include "gimbal_frame.h"
#include "robot_def.h"

#include <math.h>
#include <string.h>

/* 当 robot_def.h 尚未显式选择接口宏时，默认回退到 USB VCP，保证隔离编译零侵入。 */
#if !defined(VISION_USE_UART) && !defined(VISION_USE_VCP)
#define VISION_USE_VCP
#endif

#if defined(VISION_USE_VCP)
#include "bsp_usb.h"
#endif

#if defined(__ARM_ARCH)
#define VISION_DMB() __DMB()
#else
#define VISION_DMB() __atomic_signal_fence(__ATOMIC_SEQ_CST)
#endif

static Vision_Recv_Data_s vision_recv_data;
static Vision_Send_s vision_send_data;
static DaemonInstance *vision_daemon_instance;

#if defined(VISION_USE_UART)
static USARTInstance *vision_usart_instance;
static uint8_t vision_uart_tx_buffer[VISION_SEND_SIZE];
#elif defined(VISION_USE_VCP)
static uint8_t *vision_usb_rx_buffer;
static uint8_t vision_usb_rx_frame[VISION_RECV_SIZE];
static uint16_t vision_usb_rx_frame_len;
static volatile uint8_t vision_usb_tx_busy;
/* USB FIFO 按 4 字节字读取，发送缓存补齐到 4 字节边界防越界读，实际仍发 VISION_SEND_SIZE 字节。 */
#define VISION_USB_TX_BUF_SIZE ((VISION_SEND_SIZE + 3u) & ~3u)
static uint8_t vision_usb_tx_buffer[VISION_USB_TX_BUF_SIZE];
#endif

/* 顺序锁：偶数表示稳定可读，奇数表示写入中。 */
static volatile uint32_t vision_data_seq;
static volatile uint32_t vision_frame_id;
static Vision_Fire_Event_s vision_fire_event;
static volatile uint32_t vision_rx_tick_ms;

volatile uint32_t vision_debug_rx_callback_cnt;
volatile uint32_t vision_debug_header_fail_cnt;
volatile uint32_t vision_debug_crc_fail_cnt;
volatile uint32_t vision_debug_mode_fail_cnt;
volatile uint32_t vision_debug_value_fail_cnt;
volatile uint32_t vision_debug_parse_ok_cnt;
volatile uint8_t vision_debug_last_header;
volatile uint8_t vision_debug_last_flags;
volatile uint8_t vision_debug_last_mode;
volatile float vision_debug_last_yaw;
volatile float vision_debug_last_pitch;
volatile float vision_debug_last_yaw_vel;
volatile uint32_t vision_debug_tx_attempt_cnt;
volatile uint32_t vision_debug_tx_send_cnt;
volatile uint32_t vision_debug_tx_busy_skip_cnt;
volatile uint32_t vision_debug_tx_null_skip_cnt;
volatile Vision_Tx_Debug_s vision_debug_tx;

static float VisionWireAngleToDegree(float value)
{
    return VISION_SP_WIRE_ANGLE_IS_RAD ? value * RAD_2_DEGREE : value;
}

static float VisionReadPackedFloat(const void *address)
{
    float value;
    const volatile uint8_t *src = (const volatile uint8_t *)address;
    uint8_t *dst = (uint8_t *)&value;

    for (uint8_t i = 0u; i < sizeof(value); ++i)
        dst[i] = src[i];
    return value;
}

static uint8_t VisionAngleValueValid(float value)
{
    return (isfinite(value) && value > -1000.0f && value < 1000.0f) ? 1u : 0u;
}

static void VisionWritePackedFloat(void *address, float value)
{
    volatile uint8_t *dst = (volatile uint8_t *)address;
    const uint8_t *src = (const uint8_t *)&value;

    for (uint8_t i = 0u; i < sizeof(value); ++i)
        dst[i] = src[i];
}

static void VisionWritePackedU16(void *address, uint16_t value)
{
    volatile uint8_t *dst = (volatile uint8_t *)address;
    dst[0] = (uint8_t)(value & 0xffu);
    dst[1] = (uint8_t)(value >> 8);
}

static uint8_t VisionModeToWireMode(Work_Mode_e work_mode)
{
    switch (work_mode)
    {
    case VISION_MODE_AIM:
        return VISION_SP_MODE_AIM;
    case VISION_MODE_SMALL_BUFF:
        return VISION_SP_MODE_SMALL_BUFF;
    case VISION_MODE_BIG_BUFF:
        return VISION_SP_MODE_BIG_BUFF;
    default:
        return VISION_SP_MODE_IDLE;
    }
}

static void VisionCommitFrame(const uint8_t *data)
{
    Vision_Recv_Data_s parsed;

    parsed.mode = data[2];
    parsed.yaw = VisionReadPackedFloat(data + 3u);
    parsed.yaw_vel = VisionReadPackedFloat(data + 7u);
    parsed.yaw_acc = VisionReadPackedFloat(data + 11u);
    parsed.pitch = VisionReadPackedFloat(data + 15u);
    parsed.pitch_vel = VisionReadPackedFloat(data + 19u);
    parsed.pitch_acc = VisionReadPackedFloat(data + 23u);

    if (parsed.mode > VISION_RX_MODE_CONTROL_AND_FIRE)
    {
        vision_debug_mode_fail_cnt++;
        return;
    }
    if (!VisionAngleValueValid(parsed.yaw) || !VisionAngleValueValid(parsed.yaw_vel) ||
        !VisionAngleValueValid(parsed.yaw_acc) || !VisionAngleValueValid(parsed.pitch) ||
        !VisionAngleValueValid(parsed.pitch_vel) || !VisionAngleValueValid(parsed.pitch_acc))
    {
        vision_debug_value_fail_cnt++;
        return;
    }

    uint32_t rx_tick = HAL_GetTick();
    vision_data_seq++;
    VISION_DMB();
    /* 捕获 mode 进入 2 的上升沿，防止高包率 1->2->1 跳变被后续 mode=1 覆写丢事件。 */
    if (parsed.mode == VISION_RX_MODE_CONTROL_AND_FIRE &&
        vision_recv_data.mode != VISION_RX_MODE_CONTROL_AND_FIRE)
    {
        if (++vision_fire_event.sequence == 0u)
            ++vision_fire_event.sequence;
        vision_fire_event.rx_tick_ms = rx_tick;
    }
    vision_recv_data.mode = parsed.mode;
    vision_recv_data.yaw = VisionWireAngleToDegree(parsed.yaw);
    vision_recv_data.yaw_vel = VisionWireAngleToDegree(parsed.yaw_vel);
    vision_recv_data.yaw_acc = VisionWireAngleToDegree(parsed.yaw_acc);
    vision_recv_data.pitch = VisionWireAngleToDegree(parsed.pitch);
    vision_recv_data.pitch_vel = VisionWireAngleToDegree(parsed.pitch_vel);
    vision_recv_data.pitch_acc = VisionWireAngleToDegree(parsed.pitch_acc);

    vision_debug_parse_ok_cnt++;
    vision_frame_id++;
    vision_rx_tick_ms = rx_tick;
    vision_debug_last_mode = parsed.mode;
    vision_debug_last_yaw = vision_recv_data.yaw;
    vision_debug_last_pitch = vision_recv_data.pitch;
    vision_debug_last_yaw_vel = vision_recv_data.yaw_vel;
    VISION_DMB();
    vision_data_seq++;

    if (vision_daemon_instance != NULL)
        DaemonReload(vision_daemon_instance);
}

static void VisionDecodeFrame(const uint8_t *data)
{
    vision_debug_rx_callback_cnt++;
    vision_debug_last_header = data[0];
    vision_debug_last_flags = data[1];

    if (data[0] != VISION_SP_HEAD_0 || data[1] != VISION_SP_HEAD_1)
    {
        vision_debug_header_fail_cnt++;
        return;
    }

    if (!Vision_Verify_CRC16_Check_Sum(data, sizeof(Vision_Recv_s)))
    {
        vision_debug_crc_fail_cnt++;
        return;
    }

    VisionCommitFrame(data);
}

#if defined(VISION_USE_UART)
static void VisionDecodeCallback(void)
{
    if (vision_usart_instance != NULL)
        VisionDecodeFrame(vision_usart_instance->recv_buff);
}
#endif

#if defined(VISION_USE_VCP)
static void VisionUSBResetCallback(void)
{
    /* 仅由 USB CDC 初始化/反初始化触发，用于恢复重枚举中断的在途发送与半帧状态。 */
    vision_usb_tx_busy = 0u;
    vision_usb_rx_frame_len = 0u;
}

static void VisionUSBTransmitCallback(uint16_t sent_len)
{
    (void)sent_len;
    vision_usb_tx_busy = 0u;
}

static void VisionUSBDecodeCallback(uint16_t recv_len)
{
    uint8_t *rx_buf = vision_usb_rx_buffer;
    if (rx_buf == NULL)
        return;

    for (uint16_t i = 0u; i < recv_len; ++i)
    {
        uint8_t byte = rx_buf[i];

        if (vision_usb_rx_frame_len == 0u)
        {
            if (byte == VISION_SP_HEAD_0)
                vision_usb_rx_frame[vision_usb_rx_frame_len++] = byte;
            continue;
        }

        if (vision_usb_rx_frame_len == 1u && byte != VISION_SP_HEAD_1)
        {
            /* 连续遇到 0x53 0x53 0x50 时保留第二个 0x53 作为新帧头起点，防漏同步。 */
            vision_usb_rx_frame_len = (byte == VISION_SP_HEAD_0) ? 1u : 0u;
            if (vision_usb_rx_frame_len == 1u)
                vision_usb_rx_frame[0] = byte;
            continue;
        }

        vision_usb_rx_frame[vision_usb_rx_frame_len++] = byte;
        if (vision_usb_rx_frame_len == VISION_RECV_SIZE)
        {
            VisionDecodeFrame(vision_usb_rx_frame);
            vision_usb_rx_frame_len = 0u;
        }
    }
}
#endif

static void VisionOfflineCallback(void *id)
{
    (void)id;

    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    /* 遵守 daemon.c 并发契约：若在离开 DaemonTask 临界区后 USB/UART ISR 已收到新帧恢复在线，
     * 迟到的离线回调必须放弃清空，避免抹除新帧或破坏正在拼接的半帧。 */
    if (VisionIsOnline())
    {
        __set_PRIMASK(irq_mask);
        return;
    }
    vision_data_seq++;
    VISION_DMB();
    memset(&vision_recv_data, 0, sizeof(vision_recv_data));
    VISION_DMB();
    vision_data_seq++;
#if defined(VISION_USE_VCP)
    vision_usb_rx_frame_len = 0u;
#endif
    __set_PRIMASK(irq_mask);

#if defined(VISION_USE_UART)
    if (vision_usart_instance != NULL)
        USARTServiceInit(vision_usart_instance);
#endif

    LOGWARNING("[vision] vision offline, restart communication.");
}

Vision_Recv_Data_s *VisionInit(void *comm_handle)
{
    memset(&vision_recv_data, 0, sizeof(vision_recv_data));
    memset(&vision_send_data, 0, sizeof(vision_send_data));
    memset(&vision_fire_event, 0, sizeof(vision_fire_event));
    vision_data_seq = 0u;
    vision_frame_id = 0u;
    vision_rx_tick_ms = 0u;
    vision_send_data.header[0] = VISION_SP_HEAD_0;
    vision_send_data.header[1] = VISION_SP_HEAD_1;
    VisionWritePackedFloat(&vision_send_data.bullet_speed, VISION_DEFAULT_BULLET_SPEED_MPS);

#if defined(VISION_USE_UART)
    USART_Init_Config_s conf;
    conf.module_callback = VisionDecodeCallback;
    conf.recv_buff_size = VISION_RECV_SIZE;
    conf.usart_handle = (UART_HandleTypeDef *)comm_handle;
    vision_usart_instance = USARTRegister(&conf);
#elif defined(VISION_USE_VCP)
    (void)comm_handle;
    USB_Init_Config_s conf = {
        .tx_cbk = VisionUSBTransmitCallback,
        .rx_cbk = VisionUSBDecodeCallback,
        .reset_cbk = VisionUSBResetCallback,
    };
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    vision_usb_rx_buffer = NULL;
    vision_usb_rx_frame_len = 0u;
    vision_usb_tx_busy = 0u;
    vision_usb_rx_buffer = USBInit(conf);
    __set_PRIMASK(irq_mask);
#else
#error "Define exactly one of VISION_USE_UART or VISION_USE_VCP"
#endif

    Daemon_Init_Config_s daemon_conf = {
        .reload_count = DAEMON_COUNT_FROM_MS(VISION_OFFLINE_TIMEOUT_MS),
        .callback = VisionOfflineCallback,
#if defined(VISION_USE_UART)
        .owner_id = vision_usart_instance,
#else
        .owner_id = NULL,
#endif
        .require_first_reload = 1u,
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &vision_recv_data;
}

void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, float bullet_speed)
{
    (void)enemy_color;

    vision_send_data.header[0] = VISION_SP_HEAD_0;
    vision_send_data.header[1] = VISION_SP_HEAD_1;
    vision_send_data.mode = VisionModeToWireMode(work_mode);
    if (!(bullet_speed >= 1.0f && bullet_speed <= 60.0f))
        bullet_speed = VISION_DEFAULT_BULLET_SPEED_MPS;
    VisionWritePackedFloat(&vision_send_data.bullet_speed, bullet_speed);
}

void VisionSetBulletCount(uint16_t bullet_count)
{
    VisionWritePackedU16(&vision_send_data.bullet_count, bullet_count);
}

static uint8_t VisionQuaternionValid(const float quaternion[4])
{
    float norm2 = 0.0f;

    if (quaternion == NULL)
        return 0u;
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        if (!isfinite(quaternion[i]) || quaternion[i] > 2.0f || quaternion[i] < -2.0f)
            return 0u;
        norm2 += quaternion[i] * quaternion[i];
    }
    return (norm2 > 0.5f && norm2 < 1.5f) ? 1u : 0u;
}

void VisionSetAltitude(float yaw, float pitch, float roll, float yaw_vel,
                       float pitch_vel, const float quaternion[4])
{
    float safe_quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    uint8_t source_valid = VisionQuaternionValid(quaternion);

    vision_send_data.header[0] = VISION_SP_HEAD_0;
    vision_send_data.header[1] = VISION_SP_HEAD_1;
    (void)roll;

    /* 先转换为弧度制后再用弧度阈值校验，避免高速甩枪角速度 (>=1000 deg/s) 被误判归零。 */
    float yaw_rad = yaw * DEGREE_2_RAD;
    float pitch_rad = pitch * DEGREE_2_RAD;
    float yaw_vel_rad = yaw_vel * DEGREE_2_RAD;
    float pitch_vel_rad = pitch_vel * DEGREE_2_RAD;

    if (!VisionAngleValueValid(yaw_rad))
        yaw_rad = 0.0f;
    if (!VisionAngleValueValid(pitch_rad))
        pitch_rad = 0.0f;
    if (!VisionAngleValueValid(yaw_vel_rad))
        yaw_vel_rad = 0.0f;
    if (!VisionAngleValueValid(pitch_vel_rad))
        pitch_vel_rad = 0.0f;

    if (source_valid)
    {
        float norm2 = 0.0f;
        for (uint8_t i = 0u; i < 4u; ++i)
            norm2 += quaternion[i] * quaternion[i];
        float inv_norm = 1.0f / sqrtf(norm2);
        for (uint8_t i = 0u; i < 4u; ++i)
            safe_quaternion[i] = quaternion[i] * inv_norm;
    }

    for (uint8_t i = 0u; i < 4u; ++i)
        VisionWritePackedFloat(&vision_send_data.q[i], safe_quaternion[i]);
    VisionWritePackedFloat(&vision_send_data.yaw, yaw_rad);
    VisionWritePackedFloat(&vision_send_data.pitch, pitch_rad);
    VisionWritePackedFloat(&vision_send_data.yaw_vel, yaw_vel_rad);
    VisionWritePackedFloat(&vision_send_data.pitch_vel, pitch_vel_rad);

    /* 从最终 packed 发送帧逐字节读回并记录到自然对齐观测结构体，保证所见即所发。 */
    float wire_q[4];
    float wire_norm2 = 0.0f;
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        wire_q[i] = VisionReadPackedFloat(&vision_send_data.q[i]);
        wire_norm2 += wire_q[i] * wire_q[i];
        vision_debug_tx.q[i] = wire_q[i];
    }
    vision_debug_tx.src_ok = source_valid;
    vision_debug_tx.norm2 = wire_norm2;
    vision_debug_tx.gun_fz = GimbalGunWorldFz(wire_q);
    vision_debug_tx.yaw_rad = VisionReadPackedFloat(&vision_send_data.yaw);
    vision_debug_tx.yaw_vel_rad = VisionReadPackedFloat(&vision_send_data.yaw_vel);
    vision_debug_tx.pitch_rad = VisionReadPackedFloat(&vision_send_data.pitch);
    vision_debug_tx.pitch_vel_rad = VisionReadPackedFloat(&vision_send_data.pitch_vel);
}

void VisionGetTxDebugSnapshot(Vision_Tx_Debug_s *out)
{
    if (out == NULL)
        return;
    out->src_ok = vision_debug_tx.src_ok;
    for (uint8_t i = 0u; i < 4u; ++i)
        out->q[i] = vision_debug_tx.q[i];
    out->norm2 = vision_debug_tx.norm2;
    out->gun_fz = vision_debug_tx.gun_fz;
    out->yaw_rad = vision_debug_tx.yaw_rad;
    out->yaw_vel_rad = vision_debug_tx.yaw_vel_rad;
    out->pitch_rad = vision_debug_tx.pitch_rad;
    out->pitch_vel_rad = vision_debug_tx.pitch_vel_rad;
}

void VisionSetIMUAltitude(const float imu_quaternion[4], const float imu_gyro[3])
{
    float quaternion[4], angles[3], rates[2];
    int valid = GimbalFrameFromIMU(imu_quaternion, imu_gyro, quaternion, angles, rates);
    VisionSetAltitude(angles[0] * RAD_2_DEGREE, angles[1] * RAD_2_DEGREE,
                      angles[2] * RAD_2_DEGREE, rates[0] * RAD_2_DEGREE,
                      rates[1] * RAD_2_DEGREE, valid ? quaternion : NULL);
}

void VisionSend(void)
{
    vision_debug_tx_attempt_cnt++;

#if defined(VISION_USE_UART)
    if (vision_usart_instance == NULL)
    {
        vision_debug_tx_null_skip_cnt++;
        return;
    }

    if (vision_usart_instance->usart_handle->gState != HAL_UART_STATE_READY)
    {
        vision_debug_tx_busy_skip_cnt++;
        return;
    }

    memcpy(vision_uart_tx_buffer, &vision_send_data, sizeof(vision_uart_tx_buffer));
    Vision_Append_CRC16_Check_Sum(vision_uart_tx_buffer, sizeof(vision_uart_tx_buffer));
    vision_debug_tx_send_cnt++;
    USARTSend(vision_usart_instance, vision_uart_tx_buffer, sizeof(vision_uart_tx_buffer), USART_TRANSFER_DMA);
#else
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    if (vision_usb_tx_busy)
    {
        vision_debug_tx_busy_skip_cnt++;
        __set_PRIMASK(irq_mask);
        return;
    }

    memcpy(vision_usb_tx_buffer, &vision_send_data, VISION_SEND_SIZE);
    Vision_Append_CRC16_Check_Sum(vision_usb_tx_buffer, VISION_SEND_SIZE);
    vision_usb_tx_busy = 1u;
    uint8_t status = USBTransmit(vision_usb_tx_buffer, VISION_SEND_SIZE);
    if (status != USBD_OK)
        vision_usb_tx_busy = 0u;
    __set_PRIMASK(irq_mask);

    if (status != USBD_OK)
    {
        if (status == USBD_BUSY)
            vision_debug_tx_busy_skip_cnt++;
        else
            vision_debug_tx_null_skip_cnt++;
        return;
    }

    vision_debug_tx_send_cnt++;
#endif
}

uint8_t VisionIsOnline(void)
{
    if (vision_daemon_instance == NULL)
        return 0u;
    return DaemonIsOnline(vision_daemon_instance);
}

uint8_t VisionGetFireSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id,
                              uint32_t *rx_tick_ms, Vision_Fire_Event_s *fire_event)
{
    uint32_t seq_begin;
    uint32_t seq_end;
    uint32_t snapshot_frame_id;
    uint32_t snapshot_tick_ms;
    Vision_Fire_Event_s snapshot_fire_event;

    if (snapshot == NULL)
        return 0u;

    for (;;)
    {
        seq_begin = vision_data_seq;
        if (seq_begin & 1u)
            continue;
        VISION_DMB();
        memcpy(snapshot, &vision_recv_data, sizeof(*snapshot));
        snapshot_frame_id = vision_frame_id;
        snapshot_tick_ms = vision_rx_tick_ms;
        snapshot_fire_event = vision_fire_event;
        VISION_DMB();
        seq_end = vision_data_seq;
        if (seq_begin == seq_end && !(seq_end & 1u))
            break;
    }

    if (frame_id != NULL)
        *frame_id = snapshot_frame_id;
    if (rx_tick_ms != NULL)
        *rx_tick_ms = snapshot_tick_ms;
    if (fire_event != NULL)
        *fire_event = snapshot_fire_event;
    return 1u;
}

uint8_t VisionGetTimedSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id,
                               uint32_t *rx_tick_ms)
{
    return VisionGetFireSnapshot(snapshot, frame_id, rx_tick_ms, NULL);
}

uint8_t VisionGetSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id)
{
    return VisionGetFireSnapshot(snapshot, frame_id, NULL, NULL);
}
