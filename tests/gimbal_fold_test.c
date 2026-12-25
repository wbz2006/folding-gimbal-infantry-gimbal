/* Run production CMD, Gimbal, DM, DBUS, CAN communication and PID code. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bsp_usart.h"
#include "crc_ref.h"
#include "robot_def.h"
#ifdef TEST_MECHANICAL_CENTER
#undef GIMBAL_YAW_MECHANICAL_CENTER_DEG
#define GIMBAL_YAW_MECHANICAL_CENTER_DEG 123.0f
#endif
#include "../application/cmd/robot_cmd.c"
#include "../application/gimbal/gimbal.c"
#include "../modules/motor/DMmotor/dmmotor.c"

UART_HandleTypeDef huart1, huart5, huart9;
CAN_HandleTypeDef hcan1, hcan2, hcan3;
static uint32_t now_ms;
static CANBusStatus bus;
static attitude_t imu;
static USARTInstance receiver;
static USARTInstance video_receiver;
static uint32_t video_baud_rate;
static void (*remote_callback)(void);
static void (*video_callback)(void);
static uint8_t remote_active, imu_online = 1, imu_ready;
static uint8_t left_switch = RC_SW_DOWN, right_switch = RC_SW_UP;
static int16_t sticks[4], dial_input;
static float positions[3], velocities[3];
static uint8_t states[3] = {1, 1, 1}, fresh[3] = {1, 1, 1};
static unsigned zero_position_commands, enable_commands[16];
static unsigned disable_commands[16];
static uint32_t last_enable_time[16];
static uint8_t motor_frames[16][8];
static bool check_enable_stopped;
static Publisher_t *shoot_test_pub;

#define NEAR(actual, expected) assert(fabsf((actual) - (expected)) < 0.001f)

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return 0; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t value) { (void)value; }
float DWT_GetDeltaT(uint32_t *count) { *count = now_ms; return 0.005f; }
float DWT_GetTimeline_ms(void) { return now_ms; }
void DWT_Delay(float seconds) { (void)seconds; }
attitude_t *INS_GetData(void) { return &imu; }
uint8_t INS_IsReady(void) { return imu_ready; }
uint8_t INS_IsFeedbackValid(void) { return imu_online; }
void CANServiceTask(void) {}
uint8_t CANIsReady(const CANInstance *can) { return can != NULL; }
const CANBusStatus *CANGetBusStatus(CANInstance *can) { return &bus; }
void CANSetDLC(CANInstance *can, uint8_t length) { can->txconf.DLC = length; }
void CANSetLinkOnline(const CANInstance *can, uint8_t online) {}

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

uint8_t CANTransmit(CANInstance *can, float timeout)
{
    const uint8_t enable[8] = {255, 255, 255, 255, 255, 255, 255, DM_CMD_MOTOR_MODE};
    const uint8_t disable[8] = {255, 255, 255, 255, 255, 255, 255, DM_CMD_RESET_MODE};
    const uint8_t zero_position[8] = {255, 255, 255, 255, 255, 255, 255, DM_CMD_ZERO_POSITION};
    if (memcmp(can->tx_buff, zero_position, sizeof(zero_position)) == 0)
        ++zero_position_commands;
    if (memcmp(can->tx_buff, disable, sizeof(disable)) == 0)
        ++disable_commands[can->tx_id];
    if (memcmp(can->tx_buff, enable, sizeof(enable)) == 0)
    {
        if (check_enable_stopped)
        {
            assert(yaw_motor->stop_flag == MOTOR_STOP);
            assert(upper_pitch_motor->stop_flag == MOTOR_STOP);
            assert(lower_pitch_motor->stop_flag == MOTOR_STOP);
            assert(now_ms - last_enable_time[can->tx_id] >= DM_MOTOR_ENABLE_RETRY_MS);
        }
        ++enable_commands[can->tx_id];
        last_enable_time[can->tx_id] = now_ms;
    }
    if (can->tx_id < 16)
        memcpy(motor_frames[can->tx_id], can->tx_buff, sizeof(can->tx_buff));
    return 1;
}

void USARTSetBaudRate(UART_HandleTypeDef *usart_handle, uint32_t baud_rate)
{
    assert(usart_handle == &huart1);
    video_baud_rate = baud_rate;
}

USARTInstance *USARTRegister(USART_Init_Config_s *config)
{
    if (config->usart_handle == &huart1)
    {
        assert(video_baud_rate == (VTX_MODULE_TYPE == VTX_MODULE_VT02 ? 115200U : 921600U));
        video_callback = config->module_callback;
        video_receiver.recv_buff_size = config->recv_buff_size;
        return &video_receiver;
    }
    remote_callback = config->module_callback;
    return &receiver;
}
void USARTServiceInit(USARTInstance *instance) { (void)instance; }

static void remote_frame(void)
{
    memset(receiver.recv_buff, 0, sizeof(receiver.recv_buff));
    for (unsigned channel = 0; channel < 4; ++channel)
    {
        const unsigned value = 1024 + sticks[channel];
        for (unsigned bit = 0; bit < 11; ++bit)
            if (value & (1u << bit))
                receiver.recv_buff[(channel * 11 + bit) / 8] |= 1u << ((channel * 11 + bit) % 8);
    }
    receiver.recv_buff[5] |= (left_switch << 6) | (right_switch << 4);
    const unsigned dial = 1024 + dial_input;
    receiver.recv_buff[16] = dial;
    receiver.recv_buff[17] = dial >> 8;
    receiver.recv_len = 18;
    remote_callback();
}

static void motor_feedback(DMMotorInstance *motor, float position, float velocity, uint8_t state)
{
    CANInstance *can = motor->motor_can_instace;
    position = remainderf(position, PI2);
    const uint16_t p = float_to_uint(position, DM_P_MIN, DM_P_MAX, 16);
    const uint16_t v = float_to_uint(velocity, DM_V_MIN, DM_V_MAX, 12);
    const uint8_t frame[8] = {(state << 4) | can->tx_id, p >> 8, p, v >> 4,
                              (v << 4) | 0x07, 0xff, 25, 25};
    memcpy(can->rx_buff, frame, sizeof(frame));
    can->rx_len = sizeof(frame);
    can->can_module_callback(can);
}

static void fixed_feedback_mapping(void)
{
    const uint8_t frames[][8] = {
        {0x13, 0x00, 0x00, 0x00, 0x00, 0x00, 25, 25},
        {0x13, 0xff, 0xff, 0xff, 0xff, 0xff, 25, 25},
        {0x13, 0x80, 0x00, 0x80, 0x08, 0x00, 25, 25},
        {0x13, 0xbf, 0xff, 0x80, 0x08, 0x00, 25, 25},
        {0x13, 0x40, 0x00, 0x80, 0x08, 0x00, 25, 25},
    };
    const float expected_positions[] = {-3.141593f, 3.141593f, 0.0f, 1.5707963f, -1.5707963f};
    const float expected_angles[] = {180.0f, 180.0f, 0.0f, 90.0f, 270.0f};
    CANInstance *can = yaw_motor->motor_can_instace;
    float negative_pi_angle = 0.0f;
    for (unsigned i = 0; i < sizeof(frames) / sizeof(frames[0]); ++i)
    {
        memcpy(can->rx_buff, frames[i], sizeof(frames[i]));
        can->rx_len = sizeof(frames[i]);
        can->can_module_callback(can);
        NEAR(yaw_motor->measure.position, expected_positions[i]);
        assert(fabsf(theta_format(yaw_motor->measure.angle_single_round - expected_angles[i])) < 0.006f);
        if (i < 2)
        {
            NEAR(yaw_motor->measure.velocity, i ? 30.0f : -30.0f);
            NEAR(yaw_motor->measure.torque, i ? 10.0f : -10.0f);
            if (i == 0)
                negative_pi_angle = yaw_motor->measure.angle_single_round;
            else
                NEAR(yaw_motor->measure.angle_single_round, negative_pi_angle);
        }
    }
    puts("PASS fixed CAN feedback bytes: position +/-pi, velocity +/-30, torque +/-10, 0/90/270 degrees and continuous single-turn angle across the position seam");
}

#ifdef TEST_LOWER_PITCH_COORDINATE
static float lower_pitch_commanded_position(void)
{
    return uint_to_float(lower_pitch_motor->motor_send_mailbox.position_des,
                         DM_P_MIN, DM_P_MAX, 16);
}
#endif

static void step(void)
{
    now_ms += 5;
    DMMotorInstance *motors[] = {yaw_motor, upper_pitch_motor, lower_pitch_motor};
    for (unsigned i = 0; i < 3; ++i)
        if (fresh[i])
            motor_feedback(motors[i], positions[i], velocities[i], states[i]);
    if (remote_active)
        remote_frame();
    if (now_ms % DAEMON_TASK_PERIOD_MS == 0)
        DaemonTask();
    Shoot_Upload_Data_s shoot_feed = {0};
    PubPushMessage(shoot_test_pub, &shoot_feed);
    RobotCMDTask();
    GimbalTask();
    DMMotorControl();
}

static void live_translation(int phase)
{
    sticks[0] = phase % 2 ? 120 : -80;
    sticks[1] = phase % 3 ? -70 : 0;
    step();
    NEAR(chassis_cmd_send.vx, -1.0f * sticks[1]);
    NEAR(chassis_cmd_send.vy, 1.0f * sticks[0]);
    NEAR(chassis_cmd_send.offset_angle, theta_format(
        gimbal_fetch_data.yaw_motor_single_round_angle - GIMBAL_YAW_MECHANICAL_CENTER_DEG));
}

static void stopped(void)
{
    assert(!fold_ctrl.active);
    assert(yaw_motor->stop_flag == MOTOR_STOP);
    assert(upper_pitch_motor->stop_flag == MOTOR_STOP);
    assert(lower_pitch_motor->stop_flag == MOTOR_STOP);
}

static void calibration_keeps_motors_disabled(void)
{
    DMMotorInstance *motors[] = {yaw_motor, upper_pitch_motor, lower_pitch_motor};
    unsigned initial_enable_commands[3];
    for (unsigned i = 0; i < 3; ++i)
    {
        const unsigned id = motors[i]->motor_can_instace->tx_id;
        assert(disable_commands[id] == 1);
        assert(motor_frames[id][7] == DM_CMD_RESET_MODE);
        initial_enable_commands[i] = enable_commands[id];
    }
    remote_active = 1;
    sticks[0] = 200;
    sticks[1] = -100;
    sticks[2] = sticks[3] = 660;
    for (unsigned i = 0; i < 6200; ++i)
    {
        states[0] = states[1] = states[2] = i % 2;
        step();
        stopped();
        assert(gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE);
        assert(chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE);
        NEAR(chassis_cmd_send.vx, 0);
        NEAR(chassis_cmd_send.vy, 0);
        NEAR(chassis_cmd_send.wz, 0);
        assert(shoot_cmd_send.shoot_mode == SHOOT_OFF);
        assert(shoot_cmd_send.friction_mode == FRICTION_OFF);
        assert(shoot_cmd_send.load_mode == LOAD_STOP);
        assert(fold_ctrl.step == FOLD_STEP_LEVEL_UPPER_PITCH);
        assert(gimbal_feedback_data.action_fault_flags == GIMBAL_ACTION_FAULT_NONE);
        for (unsigned j = 0; j < 3; ++j)
        {
            const unsigned id = motors[j]->motor_can_instace->tx_id;
            assert(enable_commands[id] == initial_enable_commands[j]);
            assert(motors[j]->motor_send_mailbox.Kp == 0);
            assert(motors[j]->motor_send_mailbox.Kd == 0);
            assert(abs((int)motors[j]->motor_send_mailbox.torque_des - 2048) <= 1);
        }
    }
    remote_active = 0;
    memset(sticks, 0, sizeof(sticks));
    for (unsigned i = 0; i < 3; ++i)
        motors[i]->motor_daemon->temp_count = 0;
    imu_ready = 1;
    puts("PASS IMU startup: three driver disable commands, 31 s with no motion or enable retries");
}

static void startup_and_enable(void)
{
    fresh[0] = fresh[1] = fresh[2] = 0;
    step();
    stopped();
    remote_active = 1;
    step();
    stopped();
    assert(gimbal_feedback_data.fault.motor_offline_flags == 7);
    fresh[0] = fresh[1] = fresh[2] = 1;
    states[0] = states[1] = states[2] = 0;
    check_enable_stopped = true;
    for (unsigned i = 0; i < 60; ++i)
    {
        step();
        stopped();
    }
    assert(enable_commands[2] >= 3 && enable_commands[3] >= 3 && enable_commands[4] >= 3);
    check_enable_stopped = false;
    states[0] = states[1] = states[2] = 1;
    imu.Pitch = GIMBAL_FOLD_UPPER_PITCH_TARGET_DEG + GIMBAL_UPPER_PITCH_TOLERANCE_DEG + 2.0f;
    positions[0] = (GIMBAL_YAW_MECHANICAL_CENTER_DEG + 45) * DEGREE_2_RAD;
    positions[1] = -3.3f;
    positions[2] = 0.5f * (GIMBAL_FOLD_LOWER_PITCH_TARGET_RAD + GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD);
    step();
    assert(fold_ctrl.active && fold_ctrl.step == FOLD_STEP_LEVEL_UPPER_PITCH);
    NEAR(fold_ctrl.lower_ref, lower_pitch_motor->measure.control_position);
    puts("PASS startup waits for three real motor feedbacks; enable retries are stopped and rate limited");
}

#if defined(TEST_GIMBAL_SWITCH)
static void lower_pitch_switch_holds_load(void)
{
    remote_active = 1;
    fresh[0] = fresh[1] = fresh[2] = 1;
    states[0] = states[1] = states[2] = 1;
    imu.Pitch = 0;
    positions[0] = GIMBAL_YAW_MECHANICAL_CENTER_DEG * DEGREE_2_RAD;
    velocities[2] = 0;
    const gimbal_fold_state_e initial_states[] = {
        GIMBAL_FOLDED, GIMBAL_DEPLOYED, GIMBAL_FOLDING, GIMBAL_UNFOLDING
    };
    for (unsigned test = 0; test < 4; ++test)
    {
        const bool from_fold = test % 2 == 0;
        const float ref = test < 2 ? (from_fold ? GIMBAL_FOLD_LOWER_PITCH_TARGET_RAD :
                                                 GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD) :
            0.5f * (GIMBAL_FOLD_LOWER_PITCH_TARGET_RAD + GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD);
        left_switch = from_fold ? RC_SW_DOWN : RC_SW_MID;
        positions[2] = ref + 0.004f;
        step();
        fold_ctrl.state = initial_states[test];
        fold_ctrl.step = test < 2 ? FOLD_STEP_FINISH : FOLD_STEP_MOVE_LOWER_PITCH;
        fold_ctrl.lower_ref = ref;
        SetLowerPitchRef(ref);
        DMMotorControl();
        const float previous_position = lower_pitch_motor->mit_config.position_des;
        const uint16_t previous_kp = lower_pitch_motor->motor_send_mailbox.Kp;
        const uint16_t previous_kd = lower_pitch_motor->motor_send_mailbox.Kd;

        left_switch = from_fold ? RC_SW_MID : RC_SW_DOWN;
        step();
        assert(fold_ctrl.state == (from_fold ? GIMBAL_UNFOLDING : GIMBAL_FOLDING));
        assert(fold_ctrl.step == FOLD_STEP_LEVEL_UPPER_PITCH);
        assert(lower_pitch_motor->stop_flag == MOTOR_ENALBED);
        NEAR(lower_pitch_motor->pid_ref, ref);
        NEAR(lower_pitch_motor->mit_config.position_des, previous_position);
        assert(lower_pitch_motor->motor_send_mailbox.Kp == previous_kp);
        assert(lower_pitch_motor->motor_send_mailbox.Kd == previous_kd);

        for (unsigned i = 0; i < 60 && fold_ctrl.step != FOLD_STEP_MOVE_LOWER_PITCH; ++i)
        {
            step();
            NEAR(lower_pitch_motor->pid_ref, ref);
            NEAR(lower_pitch_motor->mit_config.position_des, previous_position);
        }
        assert(fold_ctrl.step == FOLD_STEP_MOVE_LOWER_PITCH);
        step();
        const float direction = from_fold ? -1.0f : 1.0f;
        assert(direction * (lower_pitch_motor->pid_ref - ref) > 0);
        assert(fabsf(lower_pitch_motor->pid_ref - ref) <=
               GIMBAL_LOWER_REF_RATE_RAD_S * 0.005f + 0.00001f);
    }

    dial_input = 400;
    step();
    stopped();
    positions[2] = 0.5f * (GIMBAL_FOLD_LOWER_PITCH_TARGET_RAD +
                           GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD) + 0.015f;
    dial_input = 0;
    step();
    assert(fold_ctrl.active);
    NEAR(lower_pitch_motor->pid_ref, lower_pitch_motor->measure.position);
    NEAR(lower_pitch_motor->mit_config.position_des,
         lower_pitch_motor->pid_ref + lower_pitch_motor->measure.position -
             lower_pitch_motor->measure.control_position);
    puts("PASS lower Pitch switches: both directions and mid-motion reversals retain the MIT target; stopped restart resets state");
}
#endif

#ifdef TEST_LOWER_PITCH_COORDINATE
static void lower_pitch_power_on_coordinate(void)
{
    Motor_Control_Setting_s motor_feed = {.angle_feedback_source = MOTOR_FEED};
    const float raw_positions[] = {-3.0f, -1.0f, 2.61635f, 3.0f};
    for (unsigned i = 0; i < sizeof(raw_positions) / sizeof(raw_positions[0]); ++i)
    {
        motor_feedback(yaw_motor, raw_positions[i], 0, 1);
        NEAR(yaw_motor->measure.position, raw_positions[i]);
        NEAR(yaw_motor->measure.control_position, raw_positions[i]);
        NEAR(DMMotorGetAngleMeasure(yaw_motor, &motor_feed), raw_positions[i]);
    }

    motor_feedback(lower_pitch_motor, 2.61635f, 0, 1);
    DMMotorSetPositionCenter(lower_pitch_motor, 3.1f);
    NEAR(lower_pitch_motor->measure.control_position, 2.61635f);
    DMMotorSetPositionCenter(lower_pitch_motor, -2.665f);
    NEAR(lower_pitch_motor->measure.position, 2.61635f);
    NEAR(lower_pitch_motor->measure.control_position, -3.666835f);
    DMMotorSetPositionCenter(lower_pitch_motor,
        0.5f * (GIMBAL_FOLD_LOWER_PITCH_TARGET_RAD + GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD));

    remote_active = 1;
    fresh[0] = fresh[1] = fresh[2] = 1;
    states[0] = states[1] = states[2] = 1;
    imu.Pitch = 0;
    positions[0] = GIMBAL_YAW_MECHANICAL_CENTER_DEG * DEGREE_2_RAD;
    velocities[2] = 0;
    const float mechanical_positions[] = {-2.6f, -2.2f, -1.7f, -1.3f, -0.8f};
    for (unsigned test = 0; test < sizeof(mechanical_positions) / sizeof(mechanical_positions[0]); ++test)
    {
        const float position = mechanical_positions[test];
        const bool deploying = test < 3;
        const float target = deploying ? GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD :
                                         GIMBAL_FOLD_LOWER_PITCH_TARGET_RAD;
        left_switch = deploying ? RC_SW_MID : RC_SW_DOWN;
        for (int turn = 0; turn <= 2; ++turn)
        {
            const float raw_position = position + (turn == 1 ? PI2 : turn == 2 ? -PI2 : 0);
            positions[2] = raw_position;
            dial_input = 400;
            step();
            stopped();
            NEAR(lower_pitch_motor->measure.position, position);
            NEAR(lower_pitch_motor->measure.control_position, position);

            dial_input = 0;
            step();
            assert(fold_ctrl.active);
            NEAR(fold_ctrl.lower_ref, position);
            for (unsigned i = 0; i < 80; ++i) step();
            const float direction = target > position ? 1.0f : -1.0f;
            assert(direction * (lower_pitch_motor->pid_ref - position) > 0);
            NEAR(lower_pitch_motor->mit_config.position_des,
                 lower_pitch_motor->pid_ref + lower_pitch_motor->measure.position - position);
            NEAR(lower_pitch_commanded_position(), lower_pitch_motor->mit_config.position_des);
            assert(lower_pitch_motor->mit_config.kp == GIMBAL_LOWER_PITCH_MIT_KP);
            assert(lower_pitch_motor->mit_config.kd == GIMBAL_LOWER_PITCH_MIT_KD);
            assert(lower_pitch_motor->mit_config.torque_des ==
                   GIMBAL_LOWER_PITCH_MIT_TORQUE_FF_NM);
            assert(direction * (lower_pitch_commanded_position() - position) > 0.0f);
        }
    }

    left_switch = RC_SW_MID;
    for (unsigned test = 0; test < 2; ++test)
    {
        positions[2] = GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD + (test == 0 ? 0 : PI2);
        dial_input = 400;
        step();
        dial_input = 0;
        for (unsigned i = 0; i < 100; ++i) step();
        assert(GimbalTargetReached(LOWER_PITCH_DEPLOY));
        assert(fold_ctrl.state == GIMBAL_DEPLOYED);
    }
    puts("PASS DM position coordinates: single-turn feedback, opt-in per-motor center mapping across the seam, equivalent turns; lower Pitch startup, MIT target direction and arrival without crossing the MIT seam");
}
#endif

static void folding_sequence(void)
{
    const float held_lower = fold_ctrl.lower_ref;
    const uint32_t start = fold_ctrl.action_start;
    imu.YawTotalAngle = 1376.25f;
    sticks[2] = 660;
    sticks[3] = 660;
    for (int i = 0; i < 30; ++i)
    {
        right_switch = i % 3 == 0 ? RC_SW_UP : i % 3 == 1 ? RC_SW_MID : RC_SW_DOWN;
        live_translation(i);
        assert(fold_ctrl.step == FOLD_STEP_LEVEL_UPPER_PITCH);
        NEAR(lower_pitch_motor->pid_ref, held_lower);
        NEAR(upper_pitch_motor->pid_ref, 0);
        assert(yaw_motor->stop_flag == MOTOR_STOP);
        assert(chassis_cmd_send.chassis_mode == CHASSIS_NO_FOLLOW);
        NEAR(chassis_cmd_send.wz, 0);
        NEAR(gimbal_cmd_send.pitch, 0);
        assert(fold_ctrl.action_start == start);
    }
    imu.Pitch = 0;
    imu.Gyro[0] = 0.6f;
    for (int i = 0; i < 25; ++i) live_translation(i);
    assert(fold_ctrl.step == FOLD_STEP_LEVEL_UPPER_PITCH);
    imu.Gyro[0] = 0;
    for (int i = 0; i < 25; ++i) live_translation(i);
    assert(fold_ctrl.step == FOLD_STEP_CENTER_YAW);
    assert(yaw_motor->stop_flag == MOTOR_ENALBED);
    NEAR(yaw_motor->pid_ref, imu.YawTotalAngle - theta_format(
        yaw_motor->measure.angle_single_round - GIMBAL_YAW_MECHANICAL_CENTER_DEG));
    for (int i = 0; i < 25; ++i)
    {
        live_translation(i);
        NEAR(lower_pitch_motor->pid_ref, held_lower);
        assert(fold_ctrl.step == FOLD_STEP_CENTER_YAW);
    }
    // IMU zero alone cannot satisfy mechanical centering.
    imu.YawTotalAngle = 0;
    step();
    assert(fold_ctrl.step == FOLD_STEP_CENTER_YAW);
    imu.YawTotalAngle = -720.5f;
    positions[0] = GIMBAL_YAW_MECHANICAL_CENTER_DEG * DEGREE_2_RAD;
    velocities[0] = 0.5f;
    for (int i = 0; i < 25; ++i) live_translation(i);
    assert(fold_ctrl.step == FOLD_STEP_CENTER_YAW);
    velocities[0] = 0;
    for (int i = 0; i < 25; ++i) live_translation(i);
    assert(fold_ctrl.step == FOLD_STEP_MOVE_LOWER_PITCH);
    assert(yaw_motor->stop_flag == MOTOR_ENALBED);

    imu.Pitch = GIMBAL_FOLD_UPPER_PITCH_TARGET_DEG + GIMBAL_UPPER_PITCH_TOLERANCE_DEG + 2.0f;
    step();
    assert(fold_ctrl.step == FOLD_STEP_LEVEL_UPPER_PITCH);
    const float paused_lower = fold_ctrl.lower_ref;
    positions[2] += 0.01f;
    step();
    NEAR(fold_ctrl.lower_ref, paused_lower);
    imu.Pitch = 0;
    for (int i = 0; i < 1500 && fold_ctrl.state != GIMBAL_FOLDED; ++i)
    {
        positions[2] = lower_pitch_motor->pid_ref;
        live_translation(i);
        assert(shoot_cmd_send.shoot_mode == SHOOT_OFF);
        if (fold_ctrl.step == FOLD_STEP_MOVE_LOWER_PITCH || fold_ctrl.state == GIMBAL_FOLDED)
            assert(yaw_motor->stop_flag == MOTOR_ENALBED);
    }
    assert(fold_ctrl.state == GIMBAL_FOLDED);
    puts("PASS level -> mechanical Yaw center -> lower fold, with stable gates, pause and live translation");
}

static void folded_controls(void)
{
    for (int i = 0; i < 3; ++i)
    {
        right_switch = i == 0 ? RC_SW_UP : i == 1 ? RC_SW_MID : RC_SW_DOWN;
        sticks[2] = i == 0 ? -660 : i == 1 ? 0 : 660;
        live_translation(i);
        assert(chassis_cmd_send.chassis_mode == CHASSIS_FOLDED_ROTATE);
        NEAR(chassis_cmd_send.wz, i == 0 ? -26.4f : i == 1 ? 0 : 26.4f);
        assert(yaw_motor->stop_flag == MOTOR_ENALBED);
        NEAR(upper_pitch_motor->pid_ref, 0);
    }
    const float target = gimbal_cmd_send.yaw;
    for (int i = 0; i < 12; ++i) live_translation(i);
    NEAR(gimbal_cmd_send.yaw, target);
    sticks[0] = sticks[1] = sticks[2] = sticks[3] = 0;
    step();
    NEAR(chassis_cmd_send.vx, 0);
    NEAR(chassis_cmd_send.vy, 0);
    NEAR(chassis_cmd_send.wz, 0);
    puts("PASS folded mode ignores right switch, turns chassis with left stick and never turns Yaw");
}

static void folded_yaw_holds_center(void)
{
    const float heading = imu.YawTotalAngle;
    const float remote_yaw = gimbal_cmd_send.yaw;
    const unsigned yaw_id = yaw_motor->motor_can_instace->tx_id;
    for (unsigned i = 0; i < 4000; ++i)
    {
        const float offset = i < 3200 ? 0.0f : i < 3600 ? 3.0f : -3.0f;
        positions[0] = (GIMBAL_YAW_MECHANICAL_CENTER_DEG + offset +
                        (i % 2 ? 360.0f : -360.0f)) * DEGREE_2_RAD;
        imu.YawTotalAngle += 0.25f;
        sticks[2] = i % 2 ? 660 : -660;
        step();
        assert(fold_ctrl.state == GIMBAL_FOLDED);
        assert(yaw_motor->stop_flag == MOTOR_ENALBED);
        assert(upper_pitch_motor->stop_flag == MOTOR_ENALBED);
        assert(lower_pitch_motor->stop_flag == MOTOR_ENALBED);
        assert(gimbal_feedback_data.action_fault_flags == GIMBAL_ACTION_FAULT_NONE);
        NEAR(gimbal_cmd_send.yaw, remote_yaw);
        assert(fabsf(yaw_motor->angle_PID.Err + offset) < 0.03f);
        const uint16_t torque = ((motor_frames[yaw_id][6] & 0x0f) << 8) |
                                motor_frames[yaw_id][7];
        if (offset == 0)
            assert(abs((int)torque - 2047) <= 1);
        else
        {
            assert(offset * yaw_motor->angle_PID.Output < 0);
            assert(offset * yaw_motor->speed_PID.Output < 0);
            assert(offset * ((int)torque - 2047) < 0);
        }
    }
    positions[0] = GIMBAL_YAW_MECHANICAL_CENTER_DEG * DEGREE_2_RAD;
    imu.YawTotalAngle = heading;
    sticks[2] = 0;
    step();
    imu.Gyro[2] = 0.005f;
    GimbalTask();
    NEAR(yaw_torque_feedforward, 0);
    imu.Gyro[2] = -0.005f;
    GimbalTask();
    NEAR(yaw_torque_feedforward, 0);
    imu.Gyro[2] = 0.11f;
    GimbalTask();
    NEAR(yaw_torque_feedforward, GIMBAL_YAW_RESISTANCE_FF_NM);
    imu.Gyro[2] = -0.11f;
    GimbalTask();
    NEAR(yaw_torque_feedforward, -GIMBAL_YAW_RESISTANCE_FF_NM);
    imu.Gyro[2] = 0;
    GimbalTask();
    puts("PASS folded Yaw: 20 s hold, restoring CAN torque in both directions after 16 s, heading changes, encoder wraps and stick isolation");
}

static void unfolding_and_deployed(void)
{
    left_switch = RC_SW_MID;
    right_switch = RC_SW_DOWN;
    sticks[2] = 660;
    positions[2] = GIMBAL_FOLD_LOWER_PITCH_TARGET_RAD;
    live_translation(1);
    assert(fold_ctrl.state == GIMBAL_UNFOLDING);
    for (int i = 0; i < 2000 &&
         fabsf(lower_pitch_motor->pid_ref - GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD) > 0.0001f; ++i)
    {
        live_translation(i);
        assert(fold_ctrl.state == GIMBAL_UNFOLDING);
        assert(chassis_cmd_send.chassis_mode == CHASSIS_NO_FOLLOW);
        assert(yaw_motor->stop_flag == MOTOR_STOP);
    }
    // The reference is at deploy, but actual lower feedback must reach deploy too.
    NEAR(lower_pitch_motor->pid_ref, GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD);
    positions[2] = GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD + PI2;
    for (int i = 0; i < 100 && fold_ctrl.state != GIMBAL_DEPLOYED; ++i) live_translation(i);
    assert(fold_ctrl.state == GIMBAL_DEPLOYED);
    sticks[2] = sticks[3] = 0;
    live_translation(1);
    NEAR(gimbal_cmd_send.yaw, imu.YawTotalAngle);
    assert(yaw_motor->stop_flag == MOTOR_ENALBED);
    NEAR(yaw_motor->pid_ref, imu.YawTotalAngle);
    const chassis_mode_e modes[] = {CHASSIS_NO_FOLLOW, CHASSIS_FOLLOW_GIMBAL_YAW, CHASSIS_ROTATE};
    for (int i = 0; i < 3; ++i)
    {
        right_switch = i == 0 ? RC_SW_UP : i == 1 ? RC_SW_MID : RC_SW_DOWN;
        live_translation(i);
        assert(chassis_cmd_send.chassis_mode == modes[i]);
    }
    sticks[2] = 100;
    sticks[3] = -100;
    const float yaw = gimbal_cmd_send.yaw;
    step();
    NEAR(gimbal_cmd_send.yaw, yaw - 0.1f);
    NEAR(yaw_motor->pid_ref, gimbal_cmd_send.yaw);
    NEAR(upper_pitch_motor->pid_ref, gimbal_cmd_send.pitch);
    for (int i = 0; i < 650; ++i) step();
    NEAR(gimbal_cmd_send.pitch, PITCH_MAX_ANGLE);
    sticks[3] = 660;
    for (int i = 0; i < 220; ++i) step();
    NEAR(gimbal_cmd_send.pitch, PITCH_MIN_ANGLE);
    puts("PASS unfold translates throughout, checks deploy feedback, then restores IMU control and pitch limits");
}

#ifdef TEST_VTX_CONTROL
#include "crc8.h"

static void chassis_heat_feedback(uint16_t heat, uint16_t limit, uint16_t cooling, uint8_t valid)
{
    Chassis_Upload_Data_s data = {.rest_heat = heat, .heat_limit = limit,
                                 .cooling_rate = cooling, .heat_valid = valid};
    uint8_t wire[sizeof(data) + CAN_COMM_OFFSET_BYTES] = {CAN_COMM_HEADER, sizeof(data)};
    memcpy(wire + 2, &data, sizeof(data));
    wire[sizeof(wire) - 2] = crc_8(wire + 2, sizeof(data));
    wire[sizeof(wire) - 1] = CAN_COMM_TAIL;
    CANInstance *can = cmd_can_comm->can_ins;
    for (unsigned offset = 0; offset < sizeof(wire); offset += 8)
    {
        const unsigned remaining = sizeof(wire) - offset;
        can->rx_len = remaining < 8 ? remaining : 8;
        memcpy(can->rx_buff, wire + offset, can->rx_len);
        can->can_module_callback(can);
    }
}

static void video_frame(uint16_t keys, int16_t x, int16_t y, uint8_t left)
{
    uint8_t frame[21] = {0};
    uint8_t *mouse;
    if (VTX_MODULE_TYPE == VTX_MODULE_VT03)
    {
        const uint8_t header[10] = {0xa9, 0x53, 0, 4, 0x20, 0, 1, 8, 0, 8};
        memcpy(frame, header, sizeof(header));
        mouse = frame + 10;
        frame[16] = left;
        frame[17] = keys;
        frame[18] = keys >> 8;
    }
    else
    {
        frame[0] = 0xa5;
        frame[1] = 12;
        frame[5] = 4;
        frame[6] = 3;
        mouse = frame + 7;
        frame[13] = left;
        frame[15] = keys;
        frame[16] = keys >> 8;
        Append_CRC8_Check_Sum(frame, 5);
    }
    mouse[0] = (uint16_t)x;
    mouse[1] = (uint16_t)x >> 8;
    mouse[2] = (uint16_t)y;
    mouse[3] = (uint16_t)y >> 8;
    Append_CRC16_Check_Sum(frame, sizeof(frame));
    memcpy(video_receiver.recv_buff, frame, sizeof(frame));
    video_receiver.recv_len = sizeof(frame);
    video_callback();
}

static void video_controls(void)
{
    left_switch = RC_SW_UP;
    step();
    assert(!InputValid());
    assert(RobotCMDGetFault()->control_fault_flags == APP_CONTROL_FAULT_VIDEO_OFFLINE);
    assert(chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE);
    assert(gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE);

    // A stopped gimbal runs the existing unfold sequence again before accepting mouse motion.
    for (unsigned i = 0; i < 300; ++i)
    {
        video_frame(0, 0, 0, 0);
        positions[2] = lower_pitch_motor->pid_ref;
        step();
        if (gimbal_fetch_data.fold_state == GIMBAL_DEPLOYED)
            break;
    }
    assert(gimbal_fetch_data.fold_state == GIMBAL_DEPLOYED);
    video_frame((1U << 0) | (1U << 2) | (1U << 7) | (1U << 9) | (1U << 12), 66, 33, 1);
    step();
    assert(gimbal_cmd_send.request_mode == GIMBAL_REQUEST_DEPLOY);
    assert(chassis_cmd_send.chassis_mode == CHASSIS_NO_FOLLOW);
    NEAR(chassis_cmd_send.vx, -3000);
    NEAR(chassis_cmd_send.vy, -3000);
    NEAR(gimbal_cmd_send.yaw, imu.YawTotalAngle - 1.0f);
    NEAR(gimbal_cmd_send.pitch, 0.5f);
    assert(shoot_cmd_send.shoot_mode == SHOOT_ON);
    assert(shoot_cmd_send.friction_mode == FRICTION_ON);
    assert(shoot_cmd_send.load_mode == LOAD_1_BULLET);
    NEAR(shoot_cmd_send.shoot_rate, 8);

    video_frame((1U << 1) | (1U << 3), 0, 0, 0);
    step();
    NEAR(chassis_cmd_send.vx, 3000);
    NEAR(chassis_cmd_send.vy, 3000);
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
    video_frame((1U << 8) | (1U << 11) | (1U << 12) | (1U << 13), 0, 32767, 0);
    step();
    assert(chassis_cmd_send.chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW);
    assert(chassis_cmd_send.chassis_speed_buff == 60);
    assert(shoot_cmd_send.bullet_speed == SMALL_AMU_18);
    assert(shoot_cmd_send.lid_mode == LID_CLOSE);
    NEAR(gimbal_cmd_send.pitch, PITCH_MAX_ANGLE);

    chassis_heat_feedback(50, 200, 20, 1);
    video_frame(1U << 7, 0, 0, 1);
    step();
    assert(shoot_cmd_send.load_mode == LOAD_3_BULLET);
    NEAR(shoot_cmd_send.shoot_rate, 8);
    video_frame(0, 0, 0, 0);
    step();
    chassis_heat_feedback(50, 200, 20, 1);
    video_frame(1U << 7, 0, 0, 1);
    step();
    assert(shoot_cmd_send.load_mode == LOAD_BURSTFIRE);
    NEAR(shoot_cmd_send.shoot_rate, 29.6f);
    assert(chassis_fetch_data.rest_heat == 50 && chassis_fetch_data.heat_limit == 200);
    for (unsigned i = 0; i < 20; ++i)
    {
        chassis_heat_feedback(188, 200, 20, 1);
        video_frame(0, 0, 0, 1);
        step();
    }
    NEAR(shoot_cmd_send.shoot_rate, 2);
    chassis_heat_feedback(200, 200, 20, 1);
    video_frame(0, 0, 0, 1);
    step();
    NEAR(shoot_cmd_send.shoot_rate, 0);
    chassis_heat_feedback(0, 200, 20, 0);
    video_frame(0, 0, 0, 1);
    step();
    NEAR(shoot_cmd_send.shoot_rate, 0);
    chassis_heat_feedback(0, 200, 20, 1);
    video_frame(0, 0, 0, 1);
    step();
    NEAR(shoot_cmd_send.shoot_rate, 30);
    for (unsigned i = 0; i < 20; ++i)
    {
        video_frame(0, 0, 0, 1);
        step();
    }
    assert(!chassis_link_valid);
    NEAR(shoot_cmd_send.shoot_rate, 0);

    left_switch = RC_SW_MID;
    dial_input = -300;
    step();
    assert(!chassis_link_valid && !chassis_fetch_data.heat_valid);
    assert(shoot_cmd_send.shoot_mode == SHOOT_ON);
    assert(shoot_cmd_send.load_mode == LOAD_BURSTFIRE);
    NEAR(shoot_cmd_send.shoot_rate, 8);
    chassis_heat_feedback(200, 200, 20, 1);
    step();
    assert(shoot_cmd_send.load_mode == LOAD_BURSTFIRE);
    NEAR(shoot_cmd_send.shoot_rate, 8);
    chassis_heat_feedback(0, 200, 20, 0);
    step();
    NEAR(shoot_cmd_send.shoot_rate, 8);
    left_switch = RC_SW_UP;
    video_frame(0, 0, 0, 1);
    step();
    assert(shoot_cmd_send.load_mode == LOAD_BURSTFIRE);
    NEAR(shoot_cmd_send.shoot_rate, 0);
    left_switch = RC_SW_MID;
    step();
    assert(shoot_cmd_send.load_mode == LOAD_BURSTFIRE);
    NEAR(shoot_cmd_send.shoot_rate, 8);
    dial_input = 0;
    step();
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
    assert(shoot_cmd_send.friction_mode == FRICTION_OFF);
    left_switch = RC_SW_UP;

    video_frame(1U << 7, 0, 0, 1);
    step();
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
    video_frame(0, 0, 0, 0);
    step();
    video_frame(1U << 7, 0, 0, 1);
    step();
    assert(shoot_cmd_send.load_mode == LOAD_1_BULLET);
    NEAR(shoot_cmd_send.shoot_rate, 8);
    puts("PASS production VTX/CMD heat path: remote burst fixed at 8 Hz, video heat/cooling limits, real CAN payload and link timeout");

    dial_input = 400;
    step();
    assert(chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE);
    assert(gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE);
    assert(shoot_cmd_send.shoot_mode == SHOOT_OFF);
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
    assert(shoot_cmd_send.friction_mode == FRICTION_OFF);
    dial_input = 0;
    remote_active = 0;
    for (unsigned i = 0; i < 24; ++i)
    {
        video_frame(1U, 0, 0, 1);
        step();
    }
    assert(VtxControlIsOnline());
    assert(!InputValid());
    assert(RobotCMDGetFault()->control_fault_flags == APP_CONTROL_FAULT_REMOTE_OFFLINE);
    assert(chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE);
    assert(shoot_cmd_send.shoot_mode == SHOOT_OFF);
    remote_active = 1;
    video_frame(1U, 0, 0, 1);
    step();
    assert(InputValid());
    for (unsigned i = 0; i < 24; ++i) step();
    assert(!VtxControlIsOnline());
    assert(RobotCMDGetFault()->control_fault_flags == APP_CONTROL_FAULT_VIDEO_OFFLINE);
    assert(chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE);
    assert(shoot_cmd_send.shoot_mode == SHOOT_OFF);
    NEAR(chassis_cmd_send.vx, 0);
    NEAR(chassis_cmd_send.vy, 0);

    left_switch = RC_SW_MID;
    sticks[0] = 80;
    sticks[1] = -120;
    step();
    assert(InputValid());
    NEAR(chassis_cmd_send.vx, 120);
    NEAR(chassis_cmd_send.vy, 80);

    left_switch = RC_SW_DOWN;
    imu.Pitch = 0;
    positions[0] = GIMBAL_YAW_MECHANICAL_CENTER_DEG * DEGREE_2_RAD;
    step();
    left_switch = RC_SW_UP;
    for (unsigned i = 0; i < 2000 && gimbal_fetch_data.fold_state != GIMBAL_FOLDED; ++i)
    {
        video_frame(1U, 66, 330, 1);
        positions[2] = lower_pitch_motor->pid_ref;
        step();
        assert(gimbal_cmd_send.request_mode == GIMBAL_REQUEST_FOLD);
        assert(shoot_cmd_send.shoot_mode == SHOOT_OFF);
        assert(shoot_cmd_send.load_mode == LOAD_STOP);
        NEAR(gimbal_cmd_send.pitch, 0);
    }
    assert(gimbal_fetch_data.fold_state == GIMBAL_FOLDED);
    video_frame(1U, 66, 330, 1);
    step();
    assert(chassis_cmd_send.chassis_mode == CHASSIS_FOLDED_ROTATE);
    NEAR(chassis_cmd_send.vx, -3000);
    NEAR(chassis_cmd_send.wz, 0);
    assert(shoot_cmd_send.shoot_mode == SHOOT_OFF);
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
    puts("PASS production VTX/CMD/Gimbal: keyboard and mouse, modes, pitch limit, shooting, folding, DBUS stop and VTX timeout");
}
#endif

static void reversals_faults_and_stop(void)
{
    for (int i = 0; i < 20; ++i)
    {
        left_switch = i % 2 ? RC_SW_MID : RC_SW_DOWN;
        live_translation(i);
        assert(fold_ctrl.state == (i % 2 ? GIMBAL_UNFOLDING : GIMBAL_FOLDING));
    }
    left_switch = RC_SW_DOWN;
    imu.Pitch = GIMBAL_FOLD_UPPER_PITCH_TARGET_DEG + GIMBAL_UPPER_PITCH_TOLERANCE_DEG + 2.0f;
    live_translation(0);
    const uint32_t start = fold_ctrl.action_start;
    for (int i = 0; i < 10; ++i) live_translation(i);
    assert(fold_ctrl.action_start == start);
    // 运行期 IMU 离线必须保护性停机（不置动作锁存），恢复在线后自动恢复控制。
    imu_online = 0;
    step();
    stopped();
    assert(gimbal_feedback_data.fault.imu_fault_flags & APP_IMU_FAULT_OFFLINE);
    assert(gimbal_feedback_data.action_fault_flags == GIMBAL_ACTION_FAULT_NONE);
    imu_online = 1;
    step();
    assert(fold_ctrl.active);
    const uint32_t timeout_start = fold_ctrl.action_start;
    now_ms = timeout_start + GIMBAL_ACTION_TIMEOUT_MS;
    step();
    stopped();
    assert(gimbal_feedback_data.action_fault_flags & GIMBAL_ACTION_FAULT_TIMEOUT);
    right_switch = RC_SW_MID;
    for (int i = 0; i < 3; ++i) step();
    assert(gimbal_feedback_data.action_fault_flags & GIMBAL_ACTION_FAULT_TIMEOUT);
    assert(chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE);
    right_switch = RC_SW_UP;
    step();
    assert(gimbal_feedback_data.action_fault_flags == GIMBAL_ACTION_FAULT_NONE);
    step();
    assert(fold_ctrl.active);

    states[2] = 0;
    step();
    stopped();
    positions[2] = 0.5f * (GIMBAL_FOLD_LOWER_PITCH_TARGET_RAD + GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD) + PI2;
    states[2] = 1;
    step();
    assert(fold_ctrl.active);
    NEAR(fold_ctrl.lower_ref, lower_pitch_motor->measure.control_position);
    dial_input = 400;
    step();
    stopped();
    assert(chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE);
    step();
    stopped();
    dial_input = 0;
    step();
    assert(fold_ctrl.active);
    left_switch = RC_SW_UP;
    step();
    NEAR(chassis_cmd_send.vx, 0);
    NEAR(chassis_cmd_send.vy, 0);
    remote_active = 0;
    for (int i = 0; i < 160; ++i) step();
    stopped();
    assert(RobotCMDGetFault()->control_fault_flags & APP_CONTROL_FAULT_REMOTE_OFFLINE);
    DMMotorInstance *motors[] = {yaw_motor, upper_pitch_motor, lower_pitch_motor};
    unsigned initial_enable_commands[3];
    for (unsigned i = 0; i < 3; ++i)
        initial_enable_commands[i] = enable_commands[motors[i]->motor_can_instace->tx_id];
    const float manual_positions[] = {-2.7f, -1.5f, 0.3f, 2.7f, -3.0f};
    states[2] = 0;
    for (unsigned i = 0; i < sizeof(manual_positions) / sizeof(manual_positions[0]); ++i)
    {
        positions[2] = manual_positions[i];
        step();
        stopped();
        NEAR(lower_pitch_motor->measure.position, manual_positions[i]);
        assert(lower_pitch_motor->measure.state == 0);
        for (unsigned j = 0; j < 3; ++j)
        {
            const unsigned id = motors[j]->motor_can_instace->tx_id;
            assert(!motors[j]->enable_requested);
            assert(enable_commands[id] == initial_enable_commands[j]);
        }
    }
    states[2] = 1;
    puts("PASS remote-off LiveWatch: manual lower Pitch position feedback updates while all three motors remain stopped without enable retries");
    remote_active = 1;
    left_switch = RC_SW_DOWN;
    step();
    assert(fold_ctrl.active);

    imu.Pitch = NAN;
    step();
    stopped();
    assert(gimbal_feedback_data.fault.imu_fault_flags & APP_IMU_FAULT_DATA_INVALID);
    imu.Pitch = 0;
    step();
    assert(fold_ctrl.active);
    Gimbal_Ctrl_Cmd_s invalid = gimbal_cmd_recv;
    invalid.yaw = NAN;
    PubPushMessage(gimbal_cmd_pub, &invalid);
    GimbalTask();
    stopped();
    assert(gimbal_feedback_data.fault.comm_fault_flags & APP_COMM_FAULT_INVALID_COMMAND);
    puts("PASS reversals, repeats, fault reports, timeout acknowledgment, enable recovery, emergency and invalid input");
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    RobotCMDInit();
    GimbalInit();
    shoot_test_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    assert(zero_position_commands == 0);
    assert(yaw_motor->motor_can_instace->can_handle == &hcan2);
    assert(upper_pitch_motor->motor_can_instace->can_handle == &hcan1);
    assert(lower_pitch_motor->motor_can_instace->can_handle == &hcan1);
    assert(yaw_motor->motor_settings.angle_feedback_source == OTHER_FEED);
    assert(yaw_motor->motor_settings.speed_feedback_source == OTHER_FEED);
    assert(yaw_motor->other_angle_feedback_ptr == &imu.YawTotalAngle);
    assert(yaw_motor->other_speed_feedback_ptr == &imu.Gyro[2]);
    assert(upper_pitch_motor->other_angle_feedback_ptr == &imu.Pitch);
    assert(upper_pitch_motor->other_speed_feedback_ptr == &imu.Gyro[0]);
    assert(lower_pitch_motor->other_angle_feedback_ptr == NULL);
    assert(lower_pitch_motor->motor_can_instace->can_module_callback == DMMotorDecode);
    assert(lower_pitch_motor->control_mode == DMMOTOR_CONTROL_MIT);
    assert(yaw_motor->motor_type == DM4310 && upper_pitch_motor->motor_type == DM4310 &&
           lower_pitch_motor->motor_type == DM4310);
    fixed_feedback_mapping();
    calibration_keeps_motors_disabled();
#ifdef TEST_LOWER_PITCH_COORDINATE
    lower_pitch_power_on_coordinate();
    return 0;
#endif
#ifdef TEST_GIMBAL_SWITCH
    lower_pitch_switch_holds_load();
    return 0;
#endif
    startup_and_enable();
#ifdef TEST_IMU_STARTUP
    return 0;
#endif
    folding_sequence();
    folded_controls();
    folded_yaw_holds_center();
    unfolding_and_deployed();
#ifdef TEST_VTX_CONTROL
    video_controls();
    return 0;
#endif
    reversals_faults_and_stop();
    puts("PASS all restored folding integration tests");
}
