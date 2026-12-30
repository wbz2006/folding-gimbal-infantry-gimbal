#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "BMI088reg.h"
#include "ins_task.c"

SPI_HandleTypeDef hspi2;
TIM_HandleTypeDef htim3;
SPI_HandleTypeDef *BMI088_SPI;

static uint32_t now_ms;
static double sim_time;
static float sim_dt = 0.001f;
static uint8_t spi_ok = 1;
static int fault_mode;
static int selected, command_seen, read_op, address, byte_index;
static uint8_t registers[3][128];
static int16_t raw_acc[3] = {0, 0, -5461}; /* 云台 Z 反向映射后为 +9.81 m/s^2（正水平奇点） */
static int16_t raw_gyro[3] = {0, 0, 5};
static uint16_t pwm_last = 999;

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return 0; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t value) { (void)value; }
float DWT_GetTimeline_s(void) { return (float)sim_time; }
void DWT_Delay(float seconds) { sim_time += seconds; }
float DWT_GetDeltaT(uint32_t *cnt_last) { ++(*cnt_last); return sim_dt; }
void __HAL_TIM_SetCompare(TIM_HandleTypeDef *htim, uint32_t ch, uint16_t cmp)
{ (void)htim; (void)ch; pwm_last = cmp; }
void HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t ch) { (void)htim; (void)ch; }

void BMI088_BeginTransfer(void) { spi_ok = 1; }
uint8_t BMI088_TransferFailed(void) { return !spi_ok; }
void BMI088_ACCEL_NS_L(void) { selected = 1; command_seen = 0; byte_index = 0; }
void BMI088_ACCEL_NS_H(void) { selected = 0; }
void BMI088_GYRO_NS_L(void) { selected = 2; command_seen = 0; byte_index = 0; }
void BMI088_GYRO_NS_H(void) { selected = 0; }

void arm_mat_init_f32(arm_matrix_instance_f32 *S, uint16_t nRows, uint16_t nColumns, float *pData)
{
    S->numRows = nRows;
    S->numCols = nColumns;
    S->pData = pData;
}

arm_status arm_mat_add_f32(const arm_matrix_instance_f32 *A, const arm_matrix_instance_f32 *B, arm_matrix_instance_f32 *D)
{
    size_t n = (size_t)A->numRows * A->numCols;
    for (size_t i = 0; i < n; ++i)
        D->pData[i] = A->pData[i] + B->pData[i];
    return ARM_MATH_SUCCESS;
}

arm_status arm_mat_sub_f32(const arm_matrix_instance_f32 *A, const arm_matrix_instance_f32 *B, arm_matrix_instance_f32 *D)
{
    size_t n = (size_t)A->numRows * A->numCols;
    for (size_t i = 0; i < n; ++i)
        D->pData[i] = A->pData[i] - B->pData[i];
    return ARM_MATH_SUCCESS;
}

arm_status arm_mat_mult_f32(const arm_matrix_instance_f32 *A, const arm_matrix_instance_f32 *B, arm_matrix_instance_f32 *D)
{
    for (uint16_t r = 0; r < A->numRows; ++r)
    {
        for (uint16_t c = 0; c < B->numCols; ++c)
        {
            float sum = 0.0f;
            for (uint16_t k = 0; k < A->numCols; ++k)
                sum += A->pData[r * A->numCols + k] * B->pData[k * B->numCols + c];
            D->pData[r * B->numCols + c] = sum;
        }
    }
    return ARM_MATH_SUCCESS;
}

arm_status arm_mat_trans_f32(const arm_matrix_instance_f32 *S, arm_matrix_instance_f32 *D)
{
    for (uint16_t r = 0; r < S->numRows; ++r)
        for (uint16_t c = 0; c < S->numCols; ++c)
            D->pData[c * S->numRows + r] = S->pData[r * S->numCols + c];
    return ARM_MATH_SUCCESS;
}

arm_status arm_mat_inverse_f32(const arm_matrix_instance_f32 *S, arm_matrix_instance_f32 *D)
{
    uint16_t n = S->numRows;
    float aug[6][12];
    assert(n <= 6 && S->numRows == S->numCols);
    for (uint16_t i = 0; i < n; ++i)
    {
        for (uint16_t j = 0; j < n; ++j)
        {
            aug[i][j] = S->pData[i * n + j];
            aug[i][n + j] = (i == j) ? 1.0f : 0.0f;
        }
    }
    for (uint16_t col = 0; col < n; ++col)
    {
        uint16_t pivot = col;
        float max_v = fabsf(aug[col][col]);
        for (uint16_t r = col + 1; r < n; ++r)
        {
            float v = fabsf(aug[r][col]);
            if (v > max_v) { max_v = v; pivot = r; }
        }
        if (!isfinite(max_v) || max_v < 1e-12f)
            return ARM_MATH_SINGULAR;
        if (pivot != col)
        {
            for (uint16_t j = 0; j < 2 * n; ++j)
            {
                float tmp = aug[col][j];
                aug[col][j] = aug[pivot][j];
                aug[pivot][j] = tmp;
            }
        }
        float inv_diag = 1.0f / aug[col][col];
        for (uint16_t j = 0; j < 2 * n; ++j)
            aug[col][j] *= inv_diag;
        for (uint16_t r = 0; r < n; ++r)
        {
            if (r == col) continue;
            float factor = aug[r][col];
            for (uint16_t j = 0; j < 2 * n; ++j)
                aug[r][j] -= factor * aug[col][j];
        }
    }
    for (uint16_t i = 0; i < n; ++i)
        for (uint16_t j = 0; j < n; ++j)
            D->pData[i * n + j] = aug[i][n + j];
    return ARM_MATH_SUCCESS;
}

static uint8_t word_byte(int16_t word, int index)
{
    return (uint8_t)(((uint16_t)word >> (8 * index)) & 0xFFU);
}

uint8_t BMI088_read_write_byte(uint8_t txdata)
{
    sim_time += 0.000004;
    if (!command_seen)
    {
        command_seen = 1;
        read_op = txdata & 0x80;
        address = txdata & 0x7F;
        return 0;
    }
    if (!read_op)
    {
        registers[selected][address] = txdata;
        return 0;
    }
    if (selected == 1 && byte_index++ == 0)
        return 0;
    int current = address++;
    if (selected == 1)
    {
        if (current == BMI088_ACC_CHIP_ID)
            return (fault_mode == 1) ? 0x00 : BMI088_ACC_CHIP_ID_VALUE;
        if (current == BMI088_TEMP_M && fault_mode == 3)
        {
            spi_ok = 0;
            return 0;
        }
        if (current >= BMI088_ACCEL_XOUT_L && current <= BMI088_ACCEL_ZOUT_M)
        {
            int idx = current - BMI088_ACCEL_XOUT_L;
            return word_byte(raw_acc[idx / 2], idx % 2);
        }
        if (current == BMI088_TEMP_M) return 0x10;
        if (current == BMI088_TEMP_L) return 0x00;
    }
    else
    {
        if (current == BMI088_GYRO_CHIP_ID)
            return (fault_mode == 2) ? 0x00 : BMI088_GYRO_CHIP_ID_VALUE;
        if (current >= BMI088_GYRO_X_L && current <= BMI088_GYRO_Z_H)
        {
            int idx = current - BMI088_GYRO_X_L;
            return word_byte(raw_gyro[idx / 2], idx % 2);
        }
    }
    return registers[selected][current];
}

static void assert_q_unit_finite(const float q[4])
{
    for (int i = 0; i < 4; ++i)
        assert(isfinite(q[i]));
    float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    assert(fabsf(n - 1.0f) < 1e-3f);
}

int main(void)
{
    /* 1. 水平与倒置奇点四元数构造验证（曾导致云台水平上电 Norm3d 除零 NaN） */
    float q[4] = {0};
    float acc_up[3] = {0.0f, 0.0f, 9.81f};
    float acc_down[3] = {0.0f, 0.0f, -9.81f};
    float acc_zero[3] = {0.0f, 0.0f, 0.0f};
    assert(BuildQuaternionFromAccel(acc_up, q) == 1);
    assert_q_unit_finite(q);
    assert(fabsf(q[0] - 1.0f) < 1e-4f);
    assert(BuildQuaternionFromAccel(acc_down, q) == 1);
    assert_q_unit_finite(q);
    assert(fabsf(q[0]) < 1e-4f && fabsf(q[1] - 1.0f) < 1e-4f);
    assert(BuildQuaternionFromAccel(acc_zero, q) == 0);

    /* 2. 云台 INS_Init 非阻塞失败（不再死循环）+ 恢复后成功（含 Z 反向映射） */
    fault_mode = 1;
    INS_Init();
    assert(!INS_IsInitialized());
    assert(!INS_IsReady());
    assert((INS_GetFaultFlags() & APP_IMU_FAULT_OFFLINE) != 0);
    assert(!INS_IsFeedbackValid());

    fault_mode = 0;
    sim_time = 0.0;
    INS_Init();
    assert(INS_IsInitialized());
    assert_q_unit_finite(QEKF_INS.q);
    assert(fabsf(QEKF_INS.q[0] - 1.0f) < 1e-3f);

    /* 3. BMI088_Read 双 ID 校验且失败绝不污染缓存 */
    assert(BMI088_Read(&BMI088) == 1);
    assert(BMI088_IsReadValid() == 1);
    IMU_Data_t saved = BMI088;
    raw_acc[0] = 1234;
    fault_mode = 1;
    assert(BMI088_Read(&BMI088) == 0);
    assert(BMI088_IsReadValid() == 0);
    assert(memcmp(&saved, &BMI088, sizeof(saved)) == 0);
    fault_mode = 2;
    assert(BMI088_Read(&BMI088) == 0);
    assert(memcmp(&saved, &BMI088, sizeof(saved)) == 0);
    fault_mode = 3;
    assert(BMI088_Read(&BMI088) == 0);
    assert(memcmp(&saved, &BMI088, sizeof(saved)) == 0);
    fault_mode = 0;
    raw_acc[0] = 0;

    /* 4. INS_Task 正常更新、dt=0 无 NaN、超时离线、单帧坏读保护与恢复 */
    now_ms = 100;
    sim_dt = 0.0f;
    INS_Task();
    assert(INS_IsReady());
    assert(INS_IsFeedbackValid());
    assert(INS_GetFaultFlags() == APP_IMU_FAULT_NONE);
    assert_q_unit_finite(INS.q);
    attitude_t snap;
    INS_GetAttitudeSnapshot(&snap);
    assert(snap.Accel[Z] > 9.0f); /* 校验云台坐标映射已生效 */
    assert(isfinite(snap.Yaw) && isfinite(snap.Pitch) && isfinite(snap.Roll) && isfinite(snap.YawTotalAngle));

    now_ms = 125;
    assert((INS_GetFaultFlags() & APP_IMU_FAULT_OFFLINE) != 0);
    assert(!INS_IsFeedbackValid());

    sim_dt = 0.001f;
    now_ms = 126;
    fault_mode = 1;
    INS_Task();
    assert((INS_GetFaultFlags() & APP_IMU_FAULT_DATA_INVALID) != 0);
    assert(pwm_last == 0);
    fault_mode = 0;
    now_ms = 127;
    INS_Task();
    assert(INS_IsFeedbackValid());

    /* 4.1 四元数+角速度原子快照检查 */
    float q_snap[4] = {0};
    float gyro_snap[3] = {0};
    assert(INS_GetQuaternionSnapshot(q_snap, gyro_snap) == 1);
    assert_q_unit_finite(q_snap);
    assert(isfinite(gyro_snap[0]) && isfinite(gyro_snap[1]) && isfinite(gyro_snap[2]));
    assert(INS_GetQuaternionSnapshot(NULL, NULL) == 1);
    attitude_t att_snap;
    float q_full[4] = {0};
    assert(INS_GetFullSnapshot(&att_snap, q_full) == 1);
    assert_q_unit_finite(q_full);
    assert(isfinite(att_snap.Accel[2]) && isfinite(att_snap.Pitch));

    /* 5. QuaternionEKF 大角度旋转、零加速度、NaN 输入及重复初始化保护 */
    for (int i = 0; i < 600; ++i)
    {
        float ang = (float)i * 0.03f;
        IMU_QuaternionEKF_Update(3.5f * sinf(ang), 4.0f * cosf(ang), 2.5f,
                                 9.81f * sinf(ang), 9.81f * cosf(ang), 0.0f, 0.001f);
        assert_q_unit_finite(QEKF_INS.q);
        assert(isfinite(QEKF_INS.Roll) && isfinite(QEKF_INS.Pitch) &&
               isfinite(QEKF_INS.Yaw) && isfinite(QEKF_INS.YawTotalAngle));
    }
    IMU_QuaternionEKF_Update(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.001f);
    assert_q_unit_finite(QEKF_INS.q);
    IMU_QuaternionEKF_Update(NAN, 0.0f, 0.0f, 0.0f, 0.0f, 9.81f, 0.001f);
    assert_q_unit_finite(QEKF_INS.q);
    float q_id[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    IMU_QuaternionEKF_Init(q_id, 10, 0.001f, 1000000, 1, 0);
    assert(QEKF_INS.Initialized == 1);
    assert(fabsf(QEKF_INS.IMU_QuaternionEKF.P_data[0] - 100000.0f) < 1e-3f);

    /* 6. PIDCalculate dt=0 与 NaN 输入保护 */
    PIDInstance pid;
    PID_Init_Config_s pid_cfg = {
        .Kp = 2.0f, .Ki = 1.0f, .Kd = 0.0f, .MaxOut = 10.0f,
        .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
        .IntegralLimit = 5.0f,
    };
    sim_dt = 0.0f;
    PIDInit(&pid, &pid_cfg);
    float out0 = PIDCalculate(&pid, 0.0f, 1.0f);
    assert(isfinite(out0) && fabsf(out0 - 2.0f) < 1e-4f);
    assert(PIDCalculate(&pid, NAN, 1.0f) == 0.0f);
    assert(PIDCalculate(&pid, 0.0f, NAN) == 0.0f);

    puts("PASS gimbal IMU/EKF/PID safety: singularity init, non-blocking retry, gimbal frame map, dual Chip-ID atomic read, EKF dt=0/flip/zero-acc/NaN protection, PID dt=0/NaN guard");
    return 0;
}
