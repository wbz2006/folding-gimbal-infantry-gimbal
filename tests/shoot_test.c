#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "../modules/motor/DJImotor/dji_motor.h"
#include "../application/shoot/shoot.c"

UART_HandleTypeDef huart1, huart5, huart9;
CAN_HandleTypeDef hcan1, hcan2, hcan3;
static CANBusStatus bus;
static uint8_t bus_ready = 1;
static unsigned dji_motors;
static unsigned zero_position_commands;
static unsigned loader_enable_commands;
static uint32_t now_ms;

uint32_t HAL_GetTick(void) { return now_ms; }
float DWT_GetDeltaT(uint32_t *count) { ++*count; return 0.001f; }
float DWT_GetTimeline_ms(void) { return 0.0f; }
void DWT_Delay(float seconds) { (void)seconds; }
uint32_t __get_PRIMASK(void) { return 0; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t value) { (void)value; }
void CANServiceTask(void) {}
uint8_t CANIsReady(const CANInstance *can) { return can && bus_ready; }
const CANBusStatus *CANGetBusStatus(CANInstance *can) { return can ? &bus : NULL; }
uint8_t CANTransmit(CANInstance *can, float timeout)
{
    (void)timeout;
    if (can && can->tx_buff[7] == 0xfe) ++zero_position_commands;
    static const uint8_t enable[] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfc};
    if (can && can->can_handle == &hcan2 && can->tx_id == 0x06 &&
        memcmp(can->tx_buff, enable, sizeof(enable)) == 0)
    {
        ++loader_enable_commands;
        if (loader != NULL)
        {
            assert(loader->motor_send_mailbox.Kp == 0 && loader->motor_send_mailbox.Kd == 0);
            assert(loader->motor_send_mailbox.velocity_des == 2047);
            assert(loader->motor_send_mailbox.torque_des == 2047);
        }
    }
    return 1;
}
CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    CANInstance *can = calloc(1, sizeof(*can));
    can->id = config->id;
    can->can_handle = config->can_handle;
    can->tx_id = config->tx_id;
    can->rx_id = config->rx_id;
    can->can_module_callback = config->can_module_callback;
    if (can->rx_id >= 0x201 && can->rx_id <= 0x208) ++dji_motors;
    return can;
}

static void DMFeedback(float position, uint8_t state)
{
    assert(position >= DM_P_MIN && position <= DM_P_MAX);
    CANInstance *can = loader->motor_can_instace;
    uint16_t p = (uint16_t)((position - DM_P_MIN) * 65535.0f / (DM_P_MAX - DM_P_MIN));
    can->rx_len = 8;
    can->rx_buff[0] = state << 4;
    can->rx_buff[1] = p >> 8;
    can->rx_buff[2] = p;
    can->rx_buff[3] = 0x7f;
    can->rx_buff[4] = 0xf7;
    can->rx_buff[5] = 0xff;
    can->can_module_callback(can);
}

static void DMFeedbackTorque(DMMotorInstance *motor, uint16_t torque_code)
{
    CANInstance *can = motor->motor_can_instace;
    can->rx_len = 8;
    can->rx_buff[0] = 0x10;
    can->rx_buff[4] = (uint8_t)((can->rx_buff[4] & 0xf0) | ((torque_code >> 8) & 0x0f));
    can->rx_buff[5] = (uint8_t)torque_code;
    can->can_module_callback(can);
}

static void FrictionFeedback(void)
{
    DJIMotorInstance *motors[] = {friction_l, friction_r};
    for (unsigned i = 0; i < 2; ++i)
    {
        CANInstance *can = motors[i]->motor_can_instance;
        can->rx_len = 8;
        can->can_module_callback(can);
    }
}

static void PublishShootCommand(Shoot_Ctrl_Cmd_s command)
{
    static Publisher_t *publisher;
    if (publisher == NULL)
        publisher = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    PubPushMessage(publisher, &command);
}

static void Stopped(void)
{
    assert(friction_l->stop_flag == MOTOR_STOP && friction_r->stop_flag == MOTOR_STOP);
    assert(loader->stop_flag == MOTOR_STOP);
    DMMotorControl();
    assert(loader->motor_send_mailbox.Kp == 0 && loader->motor_send_mailbox.Kd == 0);
    assert(loader->motor_send_mailbox.velocity_des == 2047);
    assert(loader->motor_send_mailbox.torque_des == 2047);
}

static void Velocity(float expected)
{
    assert(loader->stop_flag == MOTOR_ENALBED);
    assert(loader->mit_config.position_des == 0 && loader->mit_config.kp == 0);
    assert(loader->mit_config.kd == LOADER_MIT_KD && loader->mit_config.torque_des == 0);
    assert(fabsf(loader->mit_config.velocity_des-expected) < 0.0001f);
    DMMotorControl();
    float encoded_velocity = (float)loader->motor_send_mailbox.velocity_des / 4095 *
                             (DM_V_MAX-DM_V_MIN) + DM_V_MIN;
    assert(fabsf(encoded_velocity-expected) < (DM_V_MAX-DM_V_MIN) / 4095.0f);
    assert(loader->motor_send_mailbox.Kp == 0 && loader->motor_send_mailbox.Kd > 0);
}

static void LoaderBraked(void)
{
    assert(loader->stop_flag == MOTOR_ENALBED);
    assert(loader->mit_config.position_des == 0.0f && loader->mit_config.kp == 0.0f);
    assert(loader->mit_config.velocity_des == 0.0f && loader->mit_config.torque_des == 0.0f);
    assert(loader->mit_config.kd == LOADER_BRAKE_KD && LOADER_BRAKE_KD > 0.0f && LOADER_BRAKE_KD <= 0.5f);
    DMMotorControl();
    assert(loader->motor_send_mailbox.Kp == 0 && loader->motor_send_mailbox.Kd > 0);
    assert(loader->motor_send_mailbox.velocity_des == 2047);
    assert(loader->motor_send_mailbox.torque_des == 2047);
}

int main(void)
{
    assert(fabsf(DM_P_MIN + PI) < 0.000001f && fabsf(DM_P_MAX - PI) < 0.000001f);
    assert(DM_V_MIN == -30.0f && DM_V_MAX == 30.0f);
    assert(DM4310_T_MAX == 10.0f);
    // Three gimbal motors and this loader fill the production four-motor DM table.
    const Motor_Type_e gimbal_motor_types[] = {DM4340, DM4310, DM4310};
    DMMotorInstance *gimbal_motors[3];
    for (unsigned i = 0; i < 3; ++i)
    {
        Motor_Init_Config_s gimbal = {
            .can_init_config = {.can_handle = &hcan3, .tx_id = 10+i, .rx_id = 0x610+i},
            .motor_type = gimbal_motor_types[i],
        };
        const unsigned zero_commands_before = zero_position_commands;
        gimbal_motors[i] = DMMotorInit(&gimbal);
        assert(gimbal_motors[i]); DMMotorStop(gimbal_motors[i]);
        assert(zero_position_commands == zero_commands_before);
    }
    DMMotorCaliEncoder(gimbal_motors[0]);
    assert(zero_position_commands == 1);
    ShootInit();
    assert(loader && dji_motors == 2);
    assert(loader->control_mode == DMMOTOR_CONTROL_MIT);
    assert(loader->motor_can_instace->can_handle == &hcan2);
    assert(loader->motor_can_instace->tx_id == 0x06);
    assert(loader->motor_can_instace->rx_id == 0x302);
    assert(REDUCTION_RATIO_LOADER == 1.0f);

    DMMotorEnable(loader);
    DMMotorSetMITRef(loader, DM_P_MAX, 30.0f, 0, 0, 0);
    DMMotorControl();
    assert(loader->motor_send_mailbox.position_des == 65535);
    assert(loader->motor_send_mailbox.velocity_des == 3476);
    DMMotorSetMITRef(loader, DM_P_MIN, -30.0f, 0, 0, 0);
    DMMotorControl();
    assert(loader->motor_send_mailbox.position_des == 0);
    assert(loader->motor_send_mailbox.velocity_des == 618);
    DMMotorSetMITRef(loader, 0, 0, 0, 0, 10.0f);
    DMMotorControl();
    // TMAX=10 encodes the independent +7 N*m output limit below full scale.
    assert(loader->motor_send_mailbox.torque_des == 3480);
    DMMotorSetMITRef(loader, 0, 0, 0, 0, -10.0f);
    DMMotorControl();
    assert(loader->motor_send_mailbox.torque_des == 614);
    DMMotorSetMITRef(loader, 0, 0, 0, 0, 5.0f);
    DMMotorControl();
    assert(loader->motor_send_mailbox.torque_des == 3071);
    DMMotorSetMITRef(loader, 0, 0, 0, 0, -5.0f);
    DMMotorControl();
    assert(loader->motor_send_mailbox.torque_des == 1023);
    DMMotorStop(loader);
    DMMotorControl();

    DMMotorEnable(gimbal_motors[0]);
    DMMotorSetMITRef(gimbal_motors[0], 0, 0, 0, 0, 12.5f);
    DMMotorControl();
    assert(gimbal_motors[0]->motor_send_mailbox.torque_des == 4095);
    DMMotorStop(gimbal_motors[0]);
    DMMotorControl();

    ShootTask();
    assert(shoot_feedback_data.fault.comm_fault_flags & APP_COMM_FAULT_COMMAND_OFFLINE);
    assert(shoot_feedback_data.fault.motor_offline_flags == 7);
    Stopped();

    Shoot_Ctrl_Cmd_s command = {
        .shoot_mode = SHOOT_OFF, .load_mode = LOAD_STOP, .lid_mode = LID_OPEN,
        .friction_mode = FRICTION_OFF, .bullet_speed = BULLET_SPEED_NONE, .shoot_rate = 8,
    };
    FrictionFeedback(); DMFeedback(0, 1);
    DMFeedbackTorque(loader, 4095);
    assert(fabsf(loader->measure.torque - 10.0f) < 0.001f);
    DMFeedbackTorque(loader, 0);
    assert(fabsf(loader->measure.torque + 10.0f) < 0.001f);
    DMFeedbackTorque(gimbal_motors[0], 4095);
    assert(fabsf(gimbal_motors[0]->measure.torque - DM_T_MAX) < 0.001f);
    DMFeedback(0, 1);
    PublishShootCommand(command); ShootTask();
    assert(DaemonGetFaultFlags(shoot_cmd_daemon) == 0); Stopped();
    command.shoot_mode = SHOOT_ON; command.load_mode = LOAD_BURSTFIRE;
    command.friction_mode = FRICTION_ON;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    assert(friction_l->stop_flag == MOTOR_ENALBED && friction_r->stop_flag == MOTOR_ENALBED);
    command.shoot_rate = 1;
    PublishShootCommand(command); ShootTask(); Velocity(-PI2 / NUM_PER_CIRCLE);
    command.load_mode = LOAD_REVERSE;
    PublishShootCommand(command); ShootTask(); Velocity(PI2 / NUM_PER_CIRCLE);
    command.shoot_rate = 100000;
    PublishShootCommand(command); ShootTask(); Velocity(LOADER_MAX_SPEED_RAD_S);
    command.load_mode = LOAD_STOP;
    PublishShootCommand(command); ShootTask();
    LoaderBraked();
    command.load_mode = LOAD_BURSTFIRE;
    command.shoot_rate = 8;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    command.shoot_mode = SHOOT_OFF;
    PublishShootCommand(command); ShootTask(); Stopped();

    command.shoot_mode = SHOOT_ON;
    command.lid_mode = (lid_mode_e)99;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    assert(shoot_feedback_data.fault.comm_fault_flags == APP_COMM_FAULT_NONE);
    command.lid_mode = LID_OPEN;
    command.shoot_mode = (shoot_mode_e)99;
    shoot_cmd_daemon->temp_count = 1;
    PublishShootCommand(command); ShootTask();
    assert(shoot_cmd_daemon->temp_count == 1);
    assert(shoot_feedback_data.fault.comm_fault_flags & APP_COMM_FAULT_INVALID_COMMAND); Stopped();
    command.shoot_mode = SHOOT_ON;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    shoot_cmd_daemon->temp_count = 0; ShootTask();
    assert(shoot_feedback_data.fault.comm_fault_flags & APP_COMM_FAULT_COMMAND_OFFLINE); Stopped();
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);

    friction_r->daemon->temp_count = 0; ShootTask();
    assert(shoot_feedback_data.fault.motor_offline_flags == MOTOR_2_OFFLINE); Stopped();
    FrictionFeedback(); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    loader->motor_daemon->temp_count = 0; ShootTask();
    assert(shoot_feedback_data.fault.motor_offline_flags == MOTOR_3_OFFLINE); Stopped();
    DMFeedback(1, 1); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(1, 8); ShootTask();
    assert(shoot_feedback_data.fault.motor_offline_flags == MOTOR_3_OFFLINE); Stopped();
    DMFeedback(1, 1); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    ++bus.bus_off_count; ShootTask();
    assert(shoot_feedback_data.fault.motor_offline_flags == MOTOR_3_OFFLINE); Stopped();
    DMFeedback(1, 1); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    bus_ready = 0; ShootTask();
    assert(shoot_feedback_data.fault.motor_offline_flags == 7); Stopped();
    bus_ready = 1; FrictionFeedback(); DMFeedback(1, 1); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    const unsigned enables_before_recovery = loader_enable_commands;
    assert(enables_before_recovery == 1);
    command.shoot_mode = SHOOT_OFF;
    command.load_mode = LOAD_STOP;
    command.friction_mode = FRICTION_OFF;
    DMFeedback(1, 0);
    now_ms = 100;
    PublishShootCommand(command); ShootTask();
    assert(loader_enable_commands == enables_before_recovery);
    Stopped();
    assert(shoot_feedback_data.fault.motor_offline_flags == MOTOR_3_OFFLINE);
    assert(loader_enable_commands == enables_before_recovery + 1);
    now_ms = 199;
    PublishShootCommand(command); ShootTask(); Stopped();
    assert(loader_enable_commands == enables_before_recovery + 1);
    now_ms = 200;
    Stopped();
    assert(loader_enable_commands == enables_before_recovery + 2);

    now_ms = 300;
    DMMotorStop(loader); Stopped();
    assert(loader_enable_commands == enables_before_recovery + 2);
    DMFeedback(1, 8);
    PublishShootCommand(command); ShootTask(); Stopped();
    assert(loader_enable_commands == enables_before_recovery + 2);
    DMFeedback(1, 0);
    loader->motor_daemon->temp_count = 0;
    PublishShootCommand(command); ShootTask(); Stopped();
    assert(loader_enable_commands == enables_before_recovery + 2);
    DMFeedback(1, 0);
    bus_ready = 0;
    PublishShootCommand(command); ShootTask(); Stopped();
    assert(loader_enable_commands == enables_before_recovery + 2);
    bus_ready = 1;
    shoot_cmd_daemon->temp_count = 0;
    ShootTask(); Stopped();
    assert(loader_enable_commands == enables_before_recovery + 2);
    DaemonReload(shoot_cmd_daemon);
    command.shoot_mode = (shoot_mode_e)99;
    PublishShootCommand(command); ShootTask(); Stopped();
    assert(loader_enable_commands == enables_before_recovery + 2);

    DMFeedback(1, 1);
    command.shoot_mode = SHOOT_OFF;
    PublishShootCommand(command); ShootTask(); Stopped();
    assert(DaemonGetFaultFlags(shoot_cmd_daemon) == 0);
    assert(loader_enable_commands == enables_before_recovery + 2);
    command.shoot_mode = SHOOT_ON;
    command.load_mode = LOAD_BURSTFIRE;
    command.friction_mode = FRICTION_ON;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    const unsigned enables_before_driver_test = loader_enable_commands;
    now_ms = 400;
    DMFeedback(1, 0);
    DMMotorEnable(loader);
    DMMotorControl();
    assert(loader_enable_commands == enables_before_driver_test + 1);
    now_ms = 450;
    DMMotorControl();
    assert(loader_enable_commands == enables_before_driver_test + 1);
    assert(loader->motor_send_mailbox.Kp == 0 && loader->motor_send_mailbox.Kd == 0);
    assert(loader->motor_send_mailbox.velocity_des == 2047);
    assert(loader->motor_send_mailbox.torque_des == 2047);
    DMFeedback(1, 1);
    Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    assert(loader_enable_commands == enables_before_driver_test + 1);

    loader->motor_daemon->temp_count = 0;
    DaemonTask();
    assert(loader->stop_flag == MOTOR_STOP);
    now_ms = 500;
    DMFeedback(1, 0);
    DMMotorControl();
    assert(loader_enable_commands == enables_before_driver_test + 2);
    assert(loader->stop_flag == MOTOR_STOP);
    DMMotorDisable(loader);
    now_ms = 600;
    DMFeedback(1, 0);
    DMMotorControl();
    assert(loader_enable_commands == enables_before_driver_test + 2);
    DMMotorRequestEnable(loader);
    assert(loader_enable_commands == enables_before_driver_test + 2);
    DMMotorMITControl();
    assert(loader_enable_commands == enables_before_driver_test + 3);
    assert(loader->stop_flag == MOTOR_STOP);
    DMFeedback(1, 1);
    DMMotorMITControl();
    assert(loader->motor_send_mailbox.Kp == 0 && loader->motor_send_mailbox.Kd == 0);
    assert(loader->motor_send_mailbox.velocity_des == 2047);
    assert(loader->motor_send_mailbox.torque_des == 2047);

    now_ms = 1000;
    FrictionFeedback();
    DMFeedback(0, 1);
    command.shoot_mode = SHOOT_ON;
    command.friction_mode = FRICTION_ON;
    command.load_mode = LOAD_STOP;
    command.shoot_rate = 8;
    PublishShootCommand(command); ShootTask(); LoaderBraked();
    command.load_mode = LOAD_1_BULLET;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    for (unsigned i = 0; i < 3; ++i)
    {
        PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    }
    DMFeedback(-0.2f, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(-25.0f * DEGREE_2_RAD, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(-0.55f, 1);
    PublishShootCommand(command); ShootTask(); LoaderBraked();
    for (unsigned i = 0; i < 3; ++i)
    {
        PublishShootCommand(command); ShootTask(); LoaderBraked();
    }

    command.load_mode = LOAD_STOP;
    PublishShootCommand(command); ShootTask(); LoaderBraked();
    command.load_mode = LOAD_1_BULLET;
    const float second_start = loader->measure.position;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    command.load_mode = LOAD_STOP;
    DMFeedback(second_start - 0.2f, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(second_start - PI2 / NUM_PER_CIRCLE - 0.02f, 1);
    PublishShootCommand(command); ShootTask(); LoaderBraked();

    command.load_mode = LOAD_3_BULLET;
    const float triple_start = loader->measure.position;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    command.load_mode = LOAD_STOP;
    DMFeedback(triple_start - PI2 / NUM_PER_CIRCLE, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    command.load_mode = LOAD_REVERSE;
    command.shoot_rate = 0;
    DMFeedback(triple_start - 2.0f * PI2 / NUM_PER_CIRCLE, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    command.load_mode = LOAD_STOP;
    DMFeedback(triple_start - 3.0f * PI2 / NUM_PER_CIRCLE - 0.02f, 1);
    PublishShootCommand(command); ShootTask(); LoaderBraked();
    command.shoot_rate = 8;

    DMFeedback(0, 1);
    command.load_mode = LOAD_1_BULLET;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(0.6f, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(0, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(-0.55f, 1);
    PublishShootCommand(command); ShootTask(); LoaderBraked();
    command.load_mode = LOAD_STOP;
    PublishShootCommand(command); ShootTask();

    DMFeedback(DM_P_MIN + 0.2f, 1);
    command.load_mode = LOAD_1_BULLET;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(DM_P_MAX - 0.1f, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(DM_P_MAX - 0.35f, 1);
    PublishShootCommand(command); ShootTask(); LoaderBraked();
    command.load_mode = LOAD_STOP;
    PublishShootCommand(command); ShootTask();
    DMFeedback(DM_P_MAX - 0.2f, 1);
    command.load_mode = LOAD_3_BULLET;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(DM_P_MIN + 0.1f, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(DM_P_MAX - 0.2f, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(DM_P_MAX - 0.6f, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(DM_P_MAX - 1.8f, 1);
    PublishShootCommand(command); ShootTask(); LoaderBraked();

    command.load_mode = LOAD_STOP;
    PublishShootCommand(command); ShootTask();
    DMFeedback(0, 1);
    command.load_mode = LOAD_1_BULLET;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    command.shoot_mode = SHOOT_OFF;
    DMFeedback(-0.1f, 1);
    PublishShootCommand(command); ShootTask(); Stopped();
    command.shoot_mode = SHOOT_ON;
    command.load_mode = LOAD_STOP;
    DMFeedback(-1.0f, 1);
    PublishShootCommand(command); ShootTask(); LoaderBraked();
    command.load_mode = LOAD_1_BULLET;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(-1.3f, 1);
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    DMFeedback(-1.55f, 1);
    PublishShootCommand(command); ShootTask(); LoaderBraked();

    command.load_mode = LOAD_STOP;
    PublishShootCommand(command); ShootTask();
    command.load_mode = LOAD_3_BULLET;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    friction_r->daemon->temp_count = 0;
    PublishShootCommand(command); ShootTask(); Stopped();
    FrictionFeedback();
    command.load_mode = LOAD_STOP;
    PublishShootCommand(command); ShootTask(); LoaderBraked();
    command.load_mode = LOAD_1_BULLET;
    PublishShootCommand(command); ShootTask(); Velocity(-8.0f * PI2 / NUM_PER_CIRCLE);
    shoot_cmd_daemon->temp_count = 0;
    ShootTask(); Stopped();
    command.load_mode = LOAD_STOP;
    PublishShootCommand(command); ShootTask(); LoaderBraked();
    puts("PASS production finite shots: one/three bullet travel, click latching, held-key suppression, reverse movement, position wrap and interruption recovery");
    puts("PASS production shooter + real DJI/DM drivers: driver-owned enable retry, deferred requests, reconnect, stop/disable cancellation, zero output, faults and MIT control");
}
