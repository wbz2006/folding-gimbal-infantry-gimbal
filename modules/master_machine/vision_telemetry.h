#ifndef VISION_TELEMETRY_H
#define VISION_TELEMETRY_H

#include <stddef.h>
#include <stdint.h>
#include "ins_task.h"
#include "master_process.h"

/* 自瞄部署采数遥测开关：通过 UART7 (921600-8N1) 以 50 Hz 发送 16 路 JustFloat 帧供 serial-ai-station 采集。 */
#ifndef VISION_UART7_TELEMETRY_ENABLE
#define VISION_UART7_TELEMETRY_ENABLE 1U
#endif

#define VISION_TELEMETRY_CH_COUNT 16U
#define VISION_TELEMETRY_FRAME_SIZE (VISION_TELEMETRY_CH_COUNT * 4U + 4U) /* 68 字节 */
#define VISION_TELEMETRY_DIVIDER 4U /* 200 Hz RobotCMDTask 下 4 分频 = 50 Hz */

/**
 * @brief 打包 16 路 JustFloat 采数帧（小端 float32 + 帧尾 00 00 80 7F）：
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
 * @brief 周期调用（200 Hz），按 50 Hz 通过 huart7 非阻塞中断双缓冲发出 JustFloat 采数帧。
 */
void VisionTelemetryPoll(const attitude_t *att, const Vision_Tx_Debug_s *tx_dbg);

#endif /* VISION_TELEMETRY_H */
