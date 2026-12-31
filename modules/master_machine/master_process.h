#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include <stdint.h>
#include "bsp_usart.h"

/* 保留原枚举定义，确保 application/robot_def.h 与双板 CAN 协议 ABI 完全兼容。 */
typedef enum
{
    COLOR_NONE = 0,
    COLOR_BLUE = 1,
    COLOR_RED = 2,
} Enemy_Color_e;

typedef enum
{
    VISION_MODE_AIM = 0,
    VISION_MODE_SMALL_BUFF = 1,
    VISION_MODE_BIG_BUFF = 2,
} Work_Mode_e;

typedef enum
{
    BULLET_SPEED_NONE = 0,
    BIG_AMU_10 = 10,
    SMALL_AMU_15 = 15,
    BIG_AMU_16 = 16,
    SMALL_AMU_18 = 18,
    SMALL_AMU_30 = 30,
} Bullet_Speed_e;

/* 同济 SP 固定帧协议常量（帧头 'S' 'P'，线协议为弧度制） */
#define VISION_SP_HEAD_0 0x53u
#define VISION_SP_HEAD_1 0x50u
#define VISION_SP_WIRE_ANGLE_IS_RAD 1
#define VISION_DMA_RECV_SIZE 255u
/* 2026-12-31 实弹标定：28000 摩擦轮实测初速 16~18 m/s，默认上行取中值 17.0 m/s（接裁判系统后自动用实测值覆盖） */
#define VISION_DEFAULT_BULLET_SPEED_MPS 17.0f
#define VISION_OFFLINE_TIMEOUT_MS 300u

typedef enum
{
    VISION_SP_MODE_IDLE = 0,
    VISION_SP_MODE_AIM = 1,
    VISION_SP_MODE_SMALL_BUFF = 2,
    VISION_SP_MODE_BIG_BUFF = 3,
} Vision_SP_Mode_e;

typedef enum
{
    VISION_RX_MODE_IDLE = 0,
    VISION_RX_MODE_CONTROL = 1,
    VISION_RX_MODE_CONTROL_AND_FIRE = 2,
} Vision_Rx_Mode_e;

#pragma pack(push, 1)

/* 下位机 -> 视觉，固定 43 字节，线协议使用弧度制。 */
typedef struct
{
    uint8_t header[2];
    uint8_t mode;
    float q[4];
    float yaw;
    float yaw_vel;
    float pitch;
    float pitch_vel;
    float bullet_speed;
    uint16_t bullet_count;
    uint16_t checksum;
} Vision_Send_s;

/* 视觉 -> 下位机，固定 29 字节，线协议使用弧度制。 */
typedef struct
{
    uint8_t header[2];
    uint8_t mode;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint16_t checksum;
} Vision_Recv_s;

#pragma pack(pop)

/* 解码后运行时数据保持自然对齐（单位已转换为 deg / deg/s / deg/s^2），禁止直接对 packed 线帧执行 FPU 运算。 */
typedef struct
{
    uint8_t mode;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
} Vision_Recv_Data_s;

/* 板内开火上升沿事件元数据，与接收帧共享同一顺序锁。 */
typedef struct
{
    uint32_t sequence;
    uint32_t rx_tick_ms;
} Vision_Fire_Event_s;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(Vision_Send_s) == 43, "Vision_Send_s must be 43 bytes");
_Static_assert(sizeof(Vision_Recv_s) == 29, "Vision_Recv_s must be 29 bytes");
_Static_assert(sizeof(Vision_Recv_Data_s) == 28, "Vision_Recv_Data_s alignment mismatch");
#endif

#define VISION_RECV_SIZE ((uint8_t)sizeof(Vision_Recv_s))
#define VISION_SEND_SIZE ((uint8_t)sizeof(Vision_Send_s))

/* 自然对齐的发送帧调试观测结构，直接从最终 43B 发送缓存读回，便于 LiveWatch 与 UART7 遥测核对。 */
typedef struct
{
    uint8_t src_ok;
    float q[4];
    float norm2;
    float gun_fz;
    float yaw_rad;
    float yaw_vel_rad;
    float pitch_rad;
    float pitch_vel_rad;
} Vision_Tx_Debug_s;

extern volatile Vision_Tx_Debug_s vision_debug_tx;

/**
 * @brief 读取最近一次打包写入的 43B 上行调试快照（按 volatile 语义安全拷贝，不剥离限定符）
 */
void VisionGetTxDebugSnapshot(Vision_Tx_Debug_s *out);

extern volatile uint32_t vision_debug_rx_callback_cnt;
extern volatile uint32_t vision_debug_header_fail_cnt;
extern volatile uint32_t vision_debug_crc_fail_cnt;
extern volatile uint32_t vision_debug_mode_fail_cnt;
extern volatile uint32_t vision_debug_value_fail_cnt;
extern volatile uint32_t vision_debug_parse_ok_cnt;
extern volatile uint8_t vision_debug_last_header;
extern volatile uint8_t vision_debug_last_flags;
extern volatile uint8_t vision_debug_last_mode;
extern volatile float vision_debug_last_yaw;
extern volatile float vision_debug_last_pitch;
extern volatile float vision_debug_last_yaw_vel;
extern volatile uint32_t vision_debug_tx_attempt_cnt;
extern volatile uint32_t vision_debug_tx_send_cnt;
extern volatile uint32_t vision_debug_tx_busy_skip_cnt;
extern volatile uint32_t vision_debug_tx_null_skip_cnt;

/**
 * @brief 初始化视觉通信链路（UART 模式传 UART_HandleTypeDef*，USB VCP 模式传 NULL）
 */
Vision_Recv_Data_s *VisionInit(void *comm_handle);

/**
 * @brief 设置视觉发送模式与实测弹速（m/s；越界自动回退 VISION_DEFAULT_BULLET_SPEED_MPS）
 */
void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, float bullet_speed);

/**
 * @brief 设置累计发弹计数（写入上行帧 bullet_count 字段）
 */
void VisionSetBulletCount(uint16_t bullet_count);

/**
 * @brief 底层姿态打包接口：yaw/pitch/roll 单位 deg，角速度 deg/s，quaternion 为云台体->视觉世界系 q(wxyz)
 */
void VisionSetAltitude(float yaw, float pitch, float roll, float yaw_vel,
                       float pitch_vel, const float quaternion[4]);

/**
 * @brief 推荐发送入口：输入 INS 原子快照的 q(wxyz) 与机体系 gyro(rad/s)，按本车默认安装预设转换并打包
 */
void VisionSetIMUAltitude(const float imu_quaternion[4], const float imu_gyro[3]);

/**
 * @brief 计算 CRC16 并通过 USB VCP 或 UART DMA 发出 43 字节上行帧
 */
void VisionSend(void);

/**
 * @brief 检查视觉链路是否在线（首次有效帧前保持离线，超时自动离线）
 */
uint8_t VisionIsOnline(void);

/**
 * @brief 无撕裂复制最新视觉帧数据
 */
uint8_t VisionGetSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id);

/**
 * @brief 无撕裂复制最新视觉帧数据及接收时间戳（HAL_GetTick 毫秒）
 */
uint8_t VisionGetTimedSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id,
                               uint32_t *rx_tick_ms);

/**
 * @brief 无撕裂复制最新视觉帧数据、接收时间戳及最近一次 mode 进入 2 的上升沿开火事件
 */
uint8_t VisionGetFireSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id,
                              uint32_t *rx_tick_ms, Vision_Fire_Event_s *fire_event);

#endif /* MASTER_PROCESS_H */
