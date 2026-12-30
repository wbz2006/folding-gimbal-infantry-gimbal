/**
 ******************************************************************************
 * @file    ins_task.c
 * @author  Wang Hongxi
 * @author  annotation and modificaiton by neozng
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#include "ins_task.h"
#include "controller.h"
#include "QuaternionEKF.h"
#include "spi.h"
#include "tim.h"
#include "user_lib.h"
#include "general_def.h"
#include "arm_math.h"
#include "daemon.h"

static INS_t INS;
static volatile uint8_t ins_ready;
static volatile uint8_t imu_fault_flags = APP_IMU_FAULT_OFFLINE;
static volatile uint8_t has_sample;
static volatile uint32_t last_sample_tick;

uint8_t INS_IsInitialized(void)
{
    return INS.init;
}

uint8_t INS_IsReady(void)
{
    return ins_ready;
}

uint8_t INS_GetFaultFlags(void)
{
    uint8_t flags = imu_fault_flags;
    if (!INS.init || !has_sample ||
        (uint32_t)(HAL_GetTick() - last_sample_tick) >= INS_FEEDBACK_TIMEOUT_MS)
        flags |= APP_IMU_FAULT_OFFLINE;
    return flags;
}

uint8_t INS_IsFeedbackValid(void)
{
    return BMI088_IsReadValid() && INS_GetFaultFlags() == APP_IMU_FAULT_NONE;
}
static IMU_Param_t IMU_Param;

const float xb[3] = {1, 0, 0};
const float yb[3] = {0, 1, 0};
const float zb[3] = {0, 0, 1};

// 用于获取两次采样之间的时间间隔
static uint32_t INS_DWT_Count = 0;
static float dt = 0, t = 0;

static void IMU_Param_Correction(IMU_Param_t *param, float gyro[3], float accel[3]);

// 传感器 X 向左、Y 向枪口、Z 向下；云台 INS 坐标保留 X，Y 反向且 Z 向上。
static void IMUMapToGimbalFrame(float vector[3])
{
    vector[Y] = -vector[Y];
    vector[Z] = -vector[Z];
}

static void IMUPWMSet(uint16_t pwm)
{
    __HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_4, pwm);
}

static uint8_t BuildQuaternionFromAccel(const float acc_in[3], float *init_q4)
{
    float acc_init[3] = {acc_in[X], acc_in[Y], acc_in[Z]};
    float gravity_norm[3] = {0, 0, 1}; // 导航系重力加速度矢量,归一化后为(0,0,1)
    float axis_rot[3] = {0};           // 旋转轴

    float norm_sq = Dot3d(acc_init, acc_init);
    if (!isfinite(norm_sq) || norm_sq < 1e-6f)
        return 0;
    Norm3d(acc_init);
    // 计算原始加速度矢量和导航系重力加速度矢量的夹角（输入夹紧避免浮点误差触发 acosf NaN）
    float angle = acosf(float_constrain(Dot3d(acc_init, gravity_norm), -1.0f, 1.0f));
    Cross3d(acc_init, gravity_norm, axis_rot);
    // 重力方向平行时叉积为零；水平放置用单位四元数，倒置用绕 X 轴旋转 180°，避免 Norm3d 除零产 NaN。
    if (Dot3d(axis_rot, axis_rot) < 1e-12f)
        axis_rot[0] = 1.0f;
    else
        Norm3d(axis_rot);
    init_q4[0] = cosf(angle / 2.0f);
    init_q4[1] = axis_rot[0] * sinf(angle / 2.0f);
    init_q4[2] = axis_rot[1] * sinf(angle / 2.0f);
    init_q4[3] = 0.0f;
    return isfinite(init_q4[0]) && isfinite(init_q4[1]) && isfinite(init_q4[2]);
}

// 使用加速度计的数据初始化Roll和Pitch,而Yaw置0,这样可以避免在初始时候的姿态估计误差
static uint8_t InitQuaternion(float *init_q4)
{
    float acc_init[3] = {0};
    // 读取100次加速度计数据,取平均值作为初始值
    for (uint8_t i = 0; i < 100; ++i)
    {
        if (!BMI088_Read(&BMI088))
            return 0;
        acc_init[X] += BMI088.Accel[X];
        acc_init[Y] += BMI088.Accel[Y];
        acc_init[Z] += BMI088.Accel[Z];
        DWT_Delay(0.001);
    }
    for (uint8_t i = 0; i < 3; ++i)
        acc_init[i] /= 100.0f;
    IMUMapToGimbalFrame(acc_init);
    return BuildQuaternionFromAccel(acc_init, init_q4);
}

attitude_t *INS_GetData(void)
{
    return (attitude_t *)&INS.Gyro;
}

void INS_GetAttitudeSnapshot(attitude_t *out)
{
    if (out == NULL)
        return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = *(const attitude_t *)&INS.Gyro;
    __set_PRIMASK(primask);
}

uint8_t INS_GetQuaternionSnapshot(float q_out[4], float gyro_out[3])
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (q_out != NULL)
        memcpy(q_out, INS.q, sizeof(INS.q));
    if (gyro_out != NULL)
        memcpy(gyro_out, INS.Gyro, sizeof(INS.Gyro));
    uint8_t valid = INS_IsFeedbackValid();
    __set_PRIMASK(primask);
    return valid;
}

uint8_t INS_GetFullSnapshot(attitude_t *att_out, float q_out[4])
{
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
    _Static_assert(offsetof(INS_t, Accel) - offsetof(INS_t, Gyro) == offsetof(attitude_t, Accel),
                   "INS_t Gyro/Accel layout mismatch with attitude_t");
    _Static_assert(offsetof(INS_t, YawTotalAngle) - offsetof(INS_t, Gyro) == offsetof(attitude_t, YawTotalAngle),
                   "INS_t attitude tail layout mismatch with attitude_t");
#endif
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (att_out != NULL)
        *att_out = *(const attitude_t *)&INS.Gyro;
    if (q_out != NULL)
        memcpy(q_out, INS.q, sizeof(INS.q));
    uint8_t valid = INS_IsFeedbackValid();
    __set_PRIMASK(primask);
    return valid;
}

attitude_t *INS_Init(void)
{
    if (INS.init)
        return INS_GetData();

    IMUPWMSet(0);
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_4);

    // 单次非阻塞尝试：失败时保留未初始化状态供 INS 任务按间隔重试，不死循环砖死云台。
    if (BMI088Init(&hspi2, 1) != BMI088_NO_ERROR)
    {
        imu_fault_flags = APP_IMU_FAULT_OFFLINE;
        return INS_GetData();
    }
    IMU_Param.scale[X] = 1;
    IMU_Param.scale[Y] = 1;
    IMU_Param.scale[Z] = 1;
    IMU_Param.Yaw = 0;
    IMU_Param.Pitch = 0;
    IMU_Param.Roll = 0;
    IMU_Param.flag = 1;
    float init_quaternion[4] = {0};
    if (!InitQuaternion(init_quaternion))
    {
        imu_fault_flags = APP_IMU_FAULT_DATA_INVALID;
        return INS_GetData();
    }
    IMU_QuaternionEKF_Init(init_quaternion, 10, 0.001, 1000000, 1, 0);
    // noise of accel is relatively big and of high freq,thus lpf is used
    INS.AccelLPF = 0.0085f;
    DWT_GetDeltaT(&INS_DWT_Count);
    INS.init = 1;
    return INS_GetData();
}

/* 注意以1kHz的频率运行此任务 */
void INS_Task(void)
{
    static uint32_t count = 0;
    const float gravity[3] = {0, 0, 9.81f};

    dt = DWT_GetDeltaT(&INS_DWT_Count);
    if (!isfinite(dt) || dt < 0.0f)
        dt = 0.0f;
    else if (dt > 0.05f)
        dt = 0.05f;
    t += dt;
    if (!INS.init)
        return;

    // ins update
    if ((count % 1) == 0)
    {
        if (!BMI088_Read(&BMI088))
        {
            imu_fault_flags = APP_IMU_FAULT_DATA_INVALID;
            IMUPWMSet(0);
            return;
        }

        float accel_sample[3] = {BMI088.Accel[X], BMI088.Accel[Y], BMI088.Accel[Z]};
        float gyro_sample[3] = {BMI088.Gyro[X], BMI088.Gyro[Y], BMI088.Gyro[Z]};
        IMUMapToGimbalFrame(accel_sample);
        IMUMapToGimbalFrame(gyro_sample);

        // demo function,用于修正安装误差,可以不管,本demo暂时没用
        IMU_Param_Correction(&IMU_Param, gyro_sample, accel_sample);

        // 核心函数,EKF更新四元数
        IMU_QuaternionEKF_Update(gyro_sample[X], gyro_sample[Y], gyro_sample[Z],
                                 accel_sample[X], accel_sample[Y], accel_sample[Z], dt);

        if (!isfinite(QEKF_INS.Roll) || !isfinite(QEKF_INS.Pitch) ||
            !isfinite(QEKF_INS.Yaw) || !isfinite(QEKF_INS.YawTotalAngle) ||
            !isfinite(QEKF_INS.q[0]) || !isfinite(QEKF_INS.q[1]) ||
            !isfinite(QEKF_INS.q[2]) || !isfinite(QEKF_INS.q[3]))
        {
            imu_fault_flags = APP_IMU_FAULT_DATA_INVALID;
            IMUPWMSet(0);
            float recover_q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
            if (BuildQuaternionFromAccel(accel_sample, recover_q))
                IMU_QuaternionEKF_Init(recover_q, 10, 0.001, 1000000, 1, 0);
            return;
        }

        // 机体系基向量转换到导航坐标系，本例选取惯性系为导航系（使用局部 q_sample 避免临界区外写 INS.q）
        float q_sample[4];
        memcpy(q_sample, QEKF_INS.q, sizeof(q_sample));
        BodyFrameToEarthFrame(xb, INS.xn, q_sample);
        BodyFrameToEarthFrame(yb, INS.yn, q_sample);
        BodyFrameToEarthFrame(zb, INS.zn, q_sample);

        // 将重力从导航坐标系n转换到机体系b,随后根据加速度计数据计算运动加速度
        float gravity_b[3];
        EarthFrameToBodyFrame(gravity, gravity_b, q_sample);
        float lpf_denom = INS.AccelLPF + dt;
        if (lpf_denom > 1e-6f)
        {
            for (uint8_t i = 0; i < 3; ++i) // 同样过一个低通滤波
            {
                INS.MotionAccel_b[i] = (accel_sample[i] - gravity_b[i]) * dt / lpf_denom +
                                       INS.MotionAccel_b[i] * INS.AccelLPF / lpf_denom;
            }
        }
        BodyFrameToEarthFrame(INS.MotionAccel_b, INS.MotionAccel_n, q_sample); // 转换回导航系n

        // 短临界区原子提交完整姿态帧与四元数，避免控制/视觉任务读取到跨周期撕裂数据。
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        memcpy(INS.q, q_sample, sizeof(INS.q));
        INS.Accel[X] = accel_sample[X];
        INS.Accel[Y] = accel_sample[Y];
        INS.Accel[Z] = accel_sample[Z];
        INS.Gyro[X] = gyro_sample[X];
        INS.Gyro[Y] = gyro_sample[Y];
        INS.Gyro[Z] = gyro_sample[Z];
        INS.Yaw = QEKF_INS.Yaw;
        INS.Pitch = QEKF_INS.Pitch;
        INS.Roll = QEKF_INS.Roll;
        INS.YawTotalAngle = QEKF_INS.YawTotalAngle;
        last_sample_tick = HAL_GetTick();
        has_sample = 1;
        ins_ready = 1;
        imu_fault_flags = APP_IMU_FAULT_NONE;
        __set_PRIMASK(primask);
    }

    if ((count++ % 1000) == 0)
    {
        // 1Hz 可以加入monitor函数,检查IMU是否正常运行/离线
    }
}

/**
 * @brief          Transform 3dvector from BodyFrame to EarthFrame
 * @param[1]       vector in BodyFrame
 * @param[2]       vector in EarthFrame
 * @param[3]       quaternion
 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q)
{
    vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] +
                       (q[1] * q[2] - q[0] * q[3]) * vecBF[1] +
                       (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);

    vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] +
                       (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);

    vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] +
                       (q[2] * q[3] + q[0] * q[1]) * vecBF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
}

/**
 * @brief          Transform 3dvector from EarthFrame to BodyFrame
 * @param[1]       vector in EarthFrame
 * @param[2]       vector in BodyFrame
 * @param[3]       quaternion
 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q)
{
    vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] +
                       (q[1] * q[2] + q[0] * q[3]) * vecEF[1] +
                       (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);

    vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] +
                       (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);

    vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] +
                       (q[2] * q[3] - q[0] * q[1]) * vecEF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
}

/**
 * @brief reserved.用于修正IMU安装误差与标度因数误差,即陀螺仪轴和云台轴的安装偏移
 *
 *
 * @param param IMU参数
 * @param gyro  角速度
 * @param accel 加速度
 */
static void IMU_Param_Correction(IMU_Param_t *param, float gyro[3], float accel[3])
{
    static float lastYawOffset, lastPitchOffset, lastRollOffset;
    static float c_11, c_12, c_13, c_21, c_22, c_23, c_31, c_32, c_33;
    float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;

    if (fabsf(param->Yaw - lastYawOffset) > 0.001f ||
        fabsf(param->Pitch - lastPitchOffset) > 0.001f ||
        fabsf(param->Roll - lastRollOffset) > 0.001f || param->flag)
    {
        cosYaw = arm_cos_f32(param->Yaw / 57.295779513f);
        cosPitch = arm_cos_f32(param->Pitch / 57.295779513f);
        cosRoll = arm_cos_f32(param->Roll / 57.295779513f);
        sinYaw = arm_sin_f32(param->Yaw / 57.295779513f);
        sinPitch = arm_sin_f32(param->Pitch / 57.295779513f);
        sinRoll = arm_sin_f32(param->Roll / 57.295779513f);

        // 1.yaw(alpha) 2.pitch(beta) 3.roll(gamma)
        c_11 = cosYaw * cosRoll + sinYaw * sinPitch * sinRoll;
        c_12 = cosPitch * sinYaw;
        c_13 = cosYaw * sinRoll - cosRoll * sinYaw * sinPitch;
        c_21 = cosYaw * sinPitch * sinRoll - cosRoll * sinYaw;
        c_22 = cosYaw * cosPitch;
        c_23 = -sinYaw * sinRoll - cosYaw * cosRoll * sinPitch;
        c_31 = -cosPitch * sinRoll;
        c_32 = sinPitch;
        c_33 = cosPitch * cosRoll;
        param->flag = 0;
    }
    float gyro_temp[3];
    for (uint8_t i = 0; i < 3; ++i)
        gyro_temp[i] = gyro[i] * param->scale[i];

    gyro[X] = c_11 * gyro_temp[X] +
              c_12 * gyro_temp[Y] +
              c_13 * gyro_temp[Z];
    gyro[Y] = c_21 * gyro_temp[X] +
              c_22 * gyro_temp[Y] +
              c_23 * gyro_temp[Z];
    gyro[Z] = c_31 * gyro_temp[X] +
              c_32 * gyro_temp[Y] +
              c_33 * gyro_temp[Z];

    float accel_temp[3];
    for (uint8_t i = 0; i < 3; ++i)
        accel_temp[i] = accel[i];

    accel[X] = c_11 * accel_temp[X] +
               c_12 * accel_temp[Y] +
               c_13 * accel_temp[Z];
    accel[Y] = c_21 * accel_temp[X] +
               c_22 * accel_temp[Y] +
               c_23 * accel_temp[Z];
    accel[Z] = c_31 * accel_temp[X] +
               c_32 * accel_temp[Y] +
               c_33 * accel_temp[Z];

    lastYawOffset = param->Yaw;
    lastPitchOffset = param->Pitch;
    lastRollOffset = param->Roll;
}

//------------------------------------functions below are not used in this demo-------------------------------------------------
//----------------------------------you can read them for learning or programming-----------------------------------------------
//----------------------------------they could also be helpful for further design-----------------------------------------------

/**
 * @brief        Update quaternion
 */
void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt)
{
    float qa, qb, qc;

    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;
    qa = q[0];
    qb = q[1];
    qc = q[2];
    q[0] += (-qb * gx - qc * gy - q[3] * gz);
    q[1] += (qa * gx + qc * gz - q[3] * gy);
    q[2] += (qa * gy - qb * gz + q[3] * gx);
    q[3] += (qa * gz + qb * gy - qc * gx);
}

/**
 * @brief        Convert quaternion to eular angle
 */
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll)
{
    *Yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 2.0f * (q[0] * q[0] + q[1] * q[1]) - 1.0f) * 57.295779513f;
    *Pitch = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 2.0f * (q[0] * q[0] + q[3] * q[3]) - 1.0f) * 57.295779513f;
    *Roll = asinf(2.0f * (q[0] * q[2] - q[1] * q[3])) * 57.295779513f;
}

/**
 * @brief        Convert eular angle to quaternion
 */
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q)
{
    float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;
    Yaw /= 57.295779513f;
    Pitch /= 57.295779513f;
    Roll /= 57.295779513f;
    cosPitch = arm_cos_f32(Pitch / 2);
    cosYaw = arm_cos_f32(Yaw / 2);
    cosRoll = arm_cos_f32(Roll / 2);
    sinPitch = arm_sin_f32(Pitch / 2);
    sinYaw = arm_sin_f32(Yaw / 2);
    sinRoll = arm_sin_f32(Roll / 2);
    q[0] = cosPitch * cosRoll * cosYaw + sinPitch * sinRoll * sinYaw;
    q[1] = sinPitch * cosRoll * cosYaw - cosPitch * sinRoll * sinYaw;
    q[2] = sinPitch * cosRoll * sinYaw + cosPitch * sinRoll * cosYaw;
    q[3] = cosPitch * cosRoll * sinYaw - sinPitch * sinRoll * cosYaw;
}
