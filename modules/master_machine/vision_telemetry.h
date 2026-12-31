#ifndef VISION_TELEMETRY_H
#define VISION_TELEMETRY_H

#include <stddef.h>
#include <stdint.h>
#include "ins_task.h"
#include "master_process.h"

/* 自瞄部署采数遥测开关：通过 UART7 (921600-8N1) 发送 16 路 JustFloat 帧供 serial-ai-station 采集。 */
#ifndef VISION_UART7_TELEMETRY_ENABLE
#define VISION_UART7_TELEMETRY_ENABLE 1U
#endif

/* 遥测通道布局选择：
 *   0 = VISION_TELEMETRY_MODE_IMU_CAL  : 50 Hz 陀螺仪轴向与上位机四元数标定 16 路
 *   1 = VISION_TELEMETRY_MODE_YAW_DIAG : 100 Hz 自瞄 Yaw 闭环与前馈/小陀螺诊断 16 路
 */
#define VISION_TELEMETRY_MODE_IMU_CAL  0U
#define VISION_TELEMETRY_MODE_YAW_DIAG 1U
#ifndef VISION_TELEMETRY_MODE
#define VISION_TELEMETRY_MODE VISION_TELEMETRY_MODE_YAW_DIAG
#endif

#define VISION_TELEMETRY_CH_COUNT 16U
#define VISION_TELEMETRY_FRAME_SIZE (VISION_TELEMETRY_CH_COUNT * 4U + 4U) /* 68 字节 */
#define VISION_TELEMETRY_DIVIDER 4U          /* 200 Hz RobotCMDTask 下 4 分频 = 50 Hz (IMU 标定) */
#define VISION_TELEMETRY_YAW_DIAG_DIVIDER 2U /* 200 Hz RobotCMDTask 下 2 分频 = 100 Hz (Yaw 诊断) */

/**
 * @brief 自瞄 Yaw 闭环 16 路诊断快照（全部为自然对齐 float，直接映射到 JustFloat ch1..ch16）。
 */
typedef struct
{
    float timestamp_ms;         /* ch1  : HAL_GetTick() 时间戳 (ms) */
    float yaw_target_deg;       /* ch2  : 送入 Yaw 外环的多圈参考目标 (deg) */
    float yaw_actual_deg;       /* ch3  : INS.YawTotalAngle 实测多圈角 (deg) */
    float yaw_err_deg;          /* ch4  : yaw_target_deg - yaw_actual_deg (deg) */
    float yaw_vel_actual_rad_s; /* ch5  : INS.Gyro[2] 实测角速度 (rad/s) */
    float yaw_vel_ff_rad_s;     /* ch6  : 自瞄下发 Yaw 速度前馈 (rad/s) */
    float yaw_acc_ff_rad_s2;    /* ch7  : 自瞄下发 Yaw 加速度前馈 (rad/s^2) */
    float yaw_speed_ref_rad_s;  /* ch8  : 速度内环总给定 angle_PID.Output + speed_ff (rad/s) */
    float yaw_speed_pid_out_nm; /* ch9  : 速度内环 PID 输出力矩 (N*m) */
    float yaw_torque_ff_nm;     /* ch10 : 动力学力矩前馈 (N*m) */
    float yaw_torque_meas_nm;   /* ch11 : 达妙 Yaw 电机实测反馈力矩 (N*m) */
    float vision_rx_yaw_deg;    /* ch12 : 上位机原始下行单圈 yaw 目标 (deg) */
    float vision_rx_mode;       /* ch13 : 上位机下行模式 0/1/2 */
    float vision_flags;         /* ch14 : 位掩码 b0=online, b1=aim_active, b2=tracking_valid, b3=fire_active */
    float vision_frame_age_ms;  /* ch15 : 视觉帧延迟 now_ms - rx_tick_ms (ms, 未收过帧为 -1) */
    float vision_parse_ok_cnt;  /* ch16 : 累计解析成功帧数（用于核算下行真实帧率 Hz） */
} Vision_Yaw_Diag_s;

/**
 * @brief 打包 16 路 JustFloat IMU 标定帧（小端 float32 + 帧尾 00 00 80 7F）：
 *        ch1..ch3   : INS.Accel[0..2] (m/s^2)
 *        ch4..ch6   : INS.Gyro[0..2]  (rad/s)
 *        ch7..ch8   : INS.Yaw, INS.Pitch (deg)
 *        ch9..ch12  : 上行视觉四元数 q[0..3] (w, x, y, z)
 *        ch13..ch16 : 上行视觉 yaw(rad), yaw_vel(rad/s), pitch(rad), pitch_vel(rad/s)
 */
size_t VisionTelemetryBuildJustFloat(const attitude_t *att,
                                     const Vision_Tx_Debug_s *tx_dbg,
                                     uint8_t out_buf[VISION_TELEMETRY_FRAME_SIZE]);

/**
 * @brief 打包 16 路 JustFloat 自瞄 Yaw 闭环诊断帧（小端 float32 + 帧尾 00 00 80 7F）。
 */
size_t VisionTelemetryBuildYawDiagJustFloat(const Vision_Yaw_Diag_s *diag,
                                            uint8_t out_buf[VISION_TELEMETRY_FRAME_SIZE]);

/**
 * @brief 周期调用（200 Hz），按 50 Hz 通过 huart7 非阻塞中断双缓冲发出 IMU 标定帧。
 */
void VisionTelemetryPoll(const attitude_t *att, const Vision_Tx_Debug_s *tx_dbg);

/**
 * @brief 周期调用（200 Hz），按 100 Hz 通过 huart7 非阻塞中断双缓冲发出自瞄 Yaw 闭环诊断帧。
 */
void VisionTelemetryPollYawDiag(const Vision_Yaw_Diag_s *diag);

#endif /* VISION_TELEMETRY_H */
