#ifndef GIMBAL_FRAME_H
#define GIMBAL_FRAME_H

#include <math.h>
#include <stddef.h>

/**
 * @brief IMU 经 INS 底层映射后的体坐标系到视觉标准 FLU（X前/Y左/Z上）的安装预设。
 */
typedef enum
{
    /* MC02 折叠云台默认：INS 经 IMUMapToGimbalFrame 后为 X左/Y后/Z上，
     * 到视觉 FLU (X前/Y左/Z上) 为 C = Rz(+90deg)，q_out = (w, -y, x, z)。 */
    GIMBAL_FRAME_MOUNT_MC02_LEFT_BACK_UP = 0,
    /* 兼容大疆 C 板横置：INS 为 X后/Y右/Z上，C = Rz(180deg)，q_out = (w, -x, -y, z)。 */
    GIMBAL_FRAME_MOUNT_C_BOARD_BACK_RIGHT_UP = 1,
    /* INS 自身已是标准 FLU (X前/Y左/Z上)，恒等映射。 */
    GIMBAL_FRAME_MOUNT_FLU_IDENTITY = 2,
} Gimbal_Frame_Mount_e;

#ifndef GIMBAL_FRAME_DEFAULT_MOUNT
#define GIMBAL_FRAME_DEFAULT_MOUNT GIMBAL_FRAME_MOUNT_MC02_LEFT_BACK_UP
#endif

/**
 * @brief 按指定安装预设，将 INS 四元数与机体系陀螺仪角速度转换为视觉 FLU 坐标系姿态。
 *
 * @param mount       IMU 到视觉 FLU 的安装预设
 * @param imu_q       INS 四元数 q(w, x, y, z)
 * @param gyro        INS 机体系角速度 (rad/s)，可为 NULL（此时角速度输出 0）
 * @param q_out       输出：归一化后的云台体->视觉世界系四元数 q(w, x, y, z)
 * @param angles_rad  输出：标准 ZYX 欧拉角 [yaw, pitch, roll] (rad)，枪口向上 pitch 为负
 * @param rates_rad_s 输出：欧拉角速度 [yaw_vel, pitch_vel] (rad/s)
 * @return int        1 表示输入四元数合法并完成转换，0 表示输入异常（已输出单位安全姿态）
 */
static inline int GimbalFrameFromIMUEx(Gimbal_Frame_Mount_e mount,
                                       const float imu_q[4],
                                       const float gyro[3],
                                       float q_out[4],
                                       float angles_rad[3],
                                       float rates_rad_s[2])
{
    if (q_out != NULL)
    {
        q_out[0] = 1.0f;
        q_out[1] = 0.0f;
        q_out[2] = 0.0f;
        q_out[3] = 0.0f;
    }
    if (angles_rad != NULL)
    {
        angles_rad[0] = 0.0f;
        angles_rad[1] = 0.0f;
        angles_rad[2] = 0.0f;
    }
    if (rates_rad_s != NULL)
    {
        rates_rad_s[0] = 0.0f;
        rates_rad_s[1] = 0.0f;
    }
    if (imu_q == NULL)
        return 0;

    float norm2 = 0.0f;
    for (unsigned int i = 0u; i < 4u; ++i)
    {
        if (!isfinite(imu_q[i]) || fabsf(imu_q[i]) > 2.0f)
            return 0;
        norm2 += imu_q[i] * imu_q[i];
    }
    if (!(norm2 > 0.5f && norm2 < 1.5f))
        return 0;

    float inv_norm = 1.0f / sqrtf(norm2);
    float qw = imu_q[0] * inv_norm;
    float qx = imu_q[1] * inv_norm;
    float qy = imu_q[2] * inv_norm;
    float qz = imu_q[3] * inv_norm;

    float w, x, y, z;
    switch (mount)
    {
    case GIMBAL_FRAME_MOUNT_C_BOARD_BACK_RIGHT_UP:
        /* C = Rz(pi): q_out = C_q * q_ins * C_q^-1 = (w, -x, -y, z) */
        w = qw;
        x = -qx;
        y = -qy;
        z = qz;
        break;
    case GIMBAL_FRAME_MOUNT_FLU_IDENTITY:
        w = qw;
        x = qx;
        y = qy;
        z = qz;
        break;
    case GIMBAL_FRAME_MOUNT_MC02_LEFT_BACK_UP:
    default:
        /* C = Rz(+pi/2): q_out = C_q * q_ins * C_q^-1 = (w, -y, x, z) */
        w = qw;
        x = -qy;
        y = qx;
        z = qz;
        break;
    }

    if (q_out != NULL)
    {
        q_out[0] = w;
        q_out[1] = x;
        q_out[2] = y;
        q_out[3] = z;
    }

    float sin_pitch = 2.0f * (w * y - x * z);
    if (sin_pitch > 1.0f)
        sin_pitch = 1.0f;
    else if (sin_pitch < -1.0f)
        sin_pitch = -1.0f;

    float yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
    float pitch = asinf(sin_pitch); /* 枪口向上为负、向下为正，与视觉 FLU 约定一致 */
    float roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));

    if (angles_rad != NULL)
    {
        angles_rad[0] = yaw;
        angles_rad[1] = pitch;
        angles_rad[2] = roll;
    }

    if (rates_rad_s != NULL && gyro != NULL &&
        isfinite(gyro[0]) && isfinite(gyro[1]) && isfinite(gyro[2]))
    {
        float wy_vis, wz_vis;
        switch (mount)
        {
        case GIMBAL_FRAME_MOUNT_C_BOARD_BACK_RIGHT_UP:
            wy_vis = -gyro[1];
            wz_vis = gyro[2];
            break;
        case GIMBAL_FRAME_MOUNT_FLU_IDENTITY:
            wy_vis = gyro[1];
            wz_vis = gyro[2];
            break;
        case GIMBAL_FRAME_MOUNT_MC02_LEFT_BACK_UP:
        default:
            wy_vis = gyro[0];
            wz_vis = gyro[2];
            break;
        }

        float sin_roll = sinf(roll);
        float cos_roll = cosf(roll);
        float cos_pitch = cosf(pitch);
        /* 标准 ZYX 欧拉角速度投影：pitch_vel = cos(r)*wy - sin(r)*wz */
        rates_rad_s[1] = cos_roll * wy_vis - sin_roll * wz_vis;
        if (fabsf(cos_pitch) > 0.001f)
            rates_rad_s[0] = (sin_roll * wy_vis + cos_roll * wz_vis) / cos_pitch;
        else
            rates_rad_s[0] = 0.0f;
    }

    return 1;
}

static inline int GimbalFrameFromIMU(const float imu_q[4],
                                     const float gyro[3],
                                     float q_out[4],
                                     float angles_rad[3],
                                     float rates_rad_s[2])
{
    return GimbalFrameFromIMUEx(GIMBAL_FRAME_DEFAULT_MOUNT, imu_q, gyro, q_out, angles_rad, rates_rad_s);
}

/**
 * @brief 将四元数世界系航向扣除 yaw_zero_deg（左乘 Rz(-yaw_zero)），用于归中后世界系零位对齐。
 */
static inline void GimbalYawOffsetQuaternion(float q[4], float yaw_zero_deg)
{
    if (q == NULL || !isfinite(yaw_zero_deg) || yaw_zero_deg == 0.0f)
        return;

    float half_rad = yaw_zero_deg * 0.00872664626f; /* (pi / 180) / 2 */
    float c = cosf(half_rad);
    float s = sinf(half_rad);
    float w = q[0], x = q[1], y = q[2], z = q[3];

    q[0] = c * w + s * z;
    q[1] = c * x + s * y;
    q[2] = c * y - s * x;
    q[3] = c * z - s * w;
}

#endif /* GIMBAL_FRAME_H */
