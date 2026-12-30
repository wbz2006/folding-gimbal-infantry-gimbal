#ifndef GIMBAL_FRAME_H
#define GIMBAL_FRAME_H

#include <math.h>
#include <stddef.h>

/**
 * @brief IMU 经 INS 底层映射后的体坐标系到视觉标准 FLU（X前/Y左/Z上）的安装预设。
 *        设 R_vis = A * R_ins * B（B = R_{ins<-gim}，机体系角速度 omega_gim = B^T * omega_ins），
 *        编号与《陀螺仪给上位机的数据变换、采集趋势与新车部署指南》速查表一致。
 */
typedef enum
{
    /* ③ 左旋 90° 横装（MC02 折叠云台默认：INS 为 X左/Y后/Z上，B = Rz(-90deg), A = Rz(+90deg)，q_out=(w,-y,x,z)） */
    GIMBAL_FRAME_MOUNT_MC02_LEFT_BACK_UP = 0,
    /* ② 反装 180°（大疆 C 板横置：INS 为 X后/Y右/Z上，B = Rz(180deg), A = Rz(-180deg)，q_out=(w,-x,-y,z)） */
    GIMBAL_FRAME_MOUNT_C_BOARD_BACK_RIGHT_UP = 1,
    /* ① 正装 0°（INS 自身已是标准 FLU：X前/Y左/Z上，B = I, A = I，恒等映射） */
    GIMBAL_FRAME_MOUNT_FLU_IDENTITY = 2,
    /* ④ 右旋 90° 横装（INS 为 X右/Y前/Z上，B = Rz(+90deg), A = Rz(-90deg)，q_out=(w,+y,-x,z)） */
    GIMBAL_FRAME_MOUNT_RIGHT_FWD_UP = 3,
    /* ⑤ 绕前向轴翻面 180° 倒装（INS 为 X前/Y右/Z下，B = Rx(180deg), A = I，q_out=(x,-w,-z,y)） */
    GIMBAL_FRAME_MOUNT_FWD_RIGHT_DOWN = 4,
} Gimbal_Frame_Mount_e;

#ifndef GIMBAL_FRAME_DEFAULT_MOUNT
#define GIMBAL_FRAME_DEFAULT_MOUNT GIMBAL_FRAME_MOUNT_MC02_LEFT_BACK_UP
#endif

/**
 * @brief Hamilton 四元数乘法 out = p ⊗ q，顺序严格为 [w, x, y, z]。
 */
static inline void GimbalQuatMul(const float p[4], const float q[4], float out[4])
{
    float pw = p[0], px = p[1], py = p[2], pz = p[3];
    float qw = q[0], qx = q[1], qy = q[2], qz = q[3];
    out[0] = pw * qw - px * qx - py * qy - pz * qz;
    out[1] = pw * qx + px * qw + py * qz - pz * qy;
    out[2] = pw * qy - px * qz + py * qw + pz * qx;
    out[3] = pw * qz + px * qy - py * qx + pz * qw;
}

/**
 * @brief 计算枪口前向轴 +X_gim 在视觉世界系下的垂直分量 f_z = 2*(x*z - w*y)。
 *        与四元数双覆盖符号 (q == -q) 无关：抬枪时恒为正，压枪时恒为负。
 */
static inline float GimbalGunWorldFz(const float q[4])
{
    if (q == NULL)
        return 0.0f;
    return 2.0f * (q[1] * q[3] - q[0] * q[2]);
}

/**
 * @brief 内部辅助：由已对齐且单位化的云台 FLU->世界四元数与云台 FLU 机体系角速度提取 ZYX 欧拉角与欧拉角速度。
 */
static inline void GimbalExtractEulerAndRates(float w, float x, float y, float z,
                                              float q_rate, float r_rate, int gyro_valid,
                                              float angles_rad[3], float rates_rad_s[2])
{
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

    if (rates_rad_s != NULL && gyro_valid)
    {
        float sin_roll = sinf(roll);
        float cos_roll = cosf(roll);
        float cos_pitch = cosf(pitch);
        /* 标准 ZYX 欧拉角速度投影：pitch_vel = cos(r)*wy - sin(r)*wz */
        rates_rad_s[1] = cos_roll * q_rate - sin_roll * r_rate;
        if (fabsf(cos_pitch) > 0.001f)
            rates_rad_s[0] = (sin_roll * q_rate + cos_roll * r_rate) / cos_pitch;
        else
            rates_rad_s[0] = 0.0f;
    }
}

/**
 * @brief 按指定安装预设，将 INS 四元数与机体系陀螺仪角速度转换为视觉 FLU 坐标系姿态。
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
        /* ② 反装 180°: (w, -x, -y, z) */
        w = qw;
        x = -qx;
        y = -qy;
        z = qz;
        break;
    case GIMBAL_FRAME_MOUNT_FLU_IDENTITY:
        /* ① 正装 0°: (w, x, y, z) */
        w = qw;
        x = qx;
        y = qy;
        z = qz;
        break;
    case GIMBAL_FRAME_MOUNT_RIGHT_FWD_UP:
        /* ④ 右旋 90°: (w, +y, -x, z) */
        w = qw;
        x = qy;
        y = -qx;
        z = qz;
        break;
    case GIMBAL_FRAME_MOUNT_FWD_RIGHT_DOWN:
        /* ⑤ 绕 X 翻面 180° 倒装: (x, -w, -z, y) */
        w = qx;
        x = -qw;
        y = -qz;
        z = qy;
        break;
    case GIMBAL_FRAME_MOUNT_MC02_LEFT_BACK_UP:
    default:
        /* ③ 左旋 90°: (w, -y, +x, z) */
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

    int gyro_valid = (gyro != NULL && isfinite(gyro[0]) && isfinite(gyro[1]) && isfinite(gyro[2]));
    float q_rate = 0.0f, r_rate = 0.0f;
    if (gyro_valid)
    {
        switch (mount)
        {
        case GIMBAL_FRAME_MOUNT_C_BOARD_BACK_RIGHT_UP:
            q_rate = -gyro[1];
            r_rate = gyro[2];
            break;
        case GIMBAL_FRAME_MOUNT_FLU_IDENTITY:
            q_rate = gyro[1];
            r_rate = gyro[2];
            break;
        case GIMBAL_FRAME_MOUNT_RIGHT_FWD_UP:
            q_rate = -gyro[0];
            r_rate = gyro[2];
            break;
        case GIMBAL_FRAME_MOUNT_FWD_RIGHT_DOWN:
            q_rate = -gyro[1];
            r_rate = -gyro[2];
            break;
        case GIMBAL_FRAME_MOUNT_MC02_LEFT_BACK_UP:
        default:
            q_rate = gyro[0];
            r_rate = gyro[2];
            break;
        }
    }

    GimbalExtractEulerAndRates(w, x, y, z, q_rate, r_rate, gyro_valid, angles_rad, rates_rad_s);
    return 1;
}

/**
 * @brief 通用任意三维正交安装变换（支持带固定倾角的任意斜装）：
 *        q_out = q_A ⊗ q_ins ⊗ q_B，omega_gim = transpose(B) * gyro。
 */
static inline int GimbalFrameFromIMU_CustomMount(const float imu_q[4],
                                                 const float gyro[3],
                                                 const float B[3][3],
                                                 const float q_A[4],
                                                 const float q_B[4],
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
    if (imu_q == NULL || B == NULL || q_A == NULL || q_B == NULL)
        return 0;

    for (unsigned int r = 0u; r < 3u; ++r)
        for (unsigned int c = 0u; c < 3u; ++c)
            if (!isfinite(B[r][c]))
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
    float qc[4] = {
        imu_q[0] * inv_norm, imu_q[1] * inv_norm,
        imu_q[2] * inv_norm, imu_q[3] * inv_norm
    };

    float tmp[4], q_raw[4];
    GimbalQuatMul(q_A, qc, tmp);
    GimbalQuatMul(tmp, q_B, q_raw);
    float out_norm2 = q_raw[0] * q_raw[0] + q_raw[1] * q_raw[1] +
                      q_raw[2] * q_raw[2] + q_raw[3] * q_raw[3];
    if (!isfinite(out_norm2) || out_norm2 <= 0.25f)
        return 0;

    float inv_out = 1.0f / sqrtf(out_norm2);
    float w = q_raw[0] * inv_out;
    float x = q_raw[1] * inv_out;
    float y = q_raw[2] * inv_out;
    float z = q_raw[3] * inv_out;
    if (q_out != NULL)
    {
        q_out[0] = w;
        q_out[1] = x;
        q_out[2] = y;
        q_out[3] = z;
    }

    int gyro_valid = (gyro != NULL && isfinite(gyro[0]) && isfinite(gyro[1]) && isfinite(gyro[2]));
    float q_rate = 0.0f, r_rate = 0.0f;
    if (gyro_valid)
    {
        q_rate = B[0][1] * gyro[0] + B[1][1] * gyro[1] + B[2][1] * gyro[2];
        r_rate = B[0][2] * gyro[0] + B[1][2] * gyro[1] + B[2][2] * gyro[2];
    }

    GimbalExtractEulerAndRates(w, x, y, z, q_rate, r_rate, gyro_valid, angles_rad, rates_rad_s);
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
