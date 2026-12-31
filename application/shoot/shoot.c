#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "dmmotor.h"
#include "vision_telemetry.h"
#include "message_center.h"
#include "daemon.h"
#include "general_def.h"
#include "user_lib.h"
#include <stdbool.h>

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r;
static DMMotorInstance *loader;
#define LOADER_MAX_SPEED_RAD_S 6.0f
#define LOADER_MIT_KD 0.7f
#define LOADER_BRAKE_KD 0.5f
#define LOADER_FIXED_SHOT_RATE 8.0f

static loader_mode_e last_load_mode = LOAD_STOP;
static float loader_remaining_angle;
static float loader_last_position;

static Publisher_t *shoot_pub;
static Publisher_t *shoot_loader_dbg_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息
static DaemonInstance *shoot_cmd_daemon;

static void ShootPublishLoaderDebug(void)
{
    if (shoot_loader_dbg_pub == NULL)
        return;
    Shoot_Loader_Debug_s dbg = {0};
    if (loader != NULL)
    {
        dbg.stop_flag = (loader->stop_flag == MOTOR_ENALBED) ? 1U : 0U;
        dbg.vel_des_rad_s = (loader->stop_flag == MOTOR_ENALBED) ? loader->mit_config.velocity_des : 0.0f;
        dbg.vel_meas_rad_s = loader->measure.velocity;
        dbg.torque_meas_nm = loader->measure.torque;
    }
    PubPushMessage(shoot_loader_dbg_pub, &dbg);
}

void ShootInit()
{
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan1,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 10, // 20
                .Ki = 1, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508
    };
    friction_config.can_init_config.tx_id = 1,
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 2; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 0x06,
            .rx_id = 0x302,
        },
        .motor_type = DM4310,
    };
    loader = DMMotorInit(&loader_config);
    DMMotorSetControlMode(loader, DMMOTOR_CONTROL_MIT);
    DMMotorStop(loader);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_loader_dbg_pub = PubRegister(SHOOT_LOADER_DBG_TOPIC, sizeof(Shoot_Loader_Debug_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    Daemon_Init_Config_s cmd_daemon_config = {
        .reload_count = DAEMON_COUNT_FROM_MS(APP_COMMAND_TIMEOUT_MS),
        .require_first_reload = 1,
    };
    shoot_cmd_daemon = DaemonRegister(&cmd_daemon_config);
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    // 从cmd获取控制数据
    bool message_received = SubGetMessage(shoot_sub, &shoot_cmd_recv);
    // 发射模式合法检验
    bool command_valid = shoot_cmd_recv.shoot_mode == SHOOT_OFF ||
                         shoot_cmd_recv.shoot_mode == SHOOT_ON;
    if (message_received && command_valid)
        DaemonReload(shoot_cmd_daemon);

    App_Fault_s *fault = &shoot_feedback_data.fault;
    memset(fault, 0, sizeof(*fault));
    if (!DaemonIsOnline(shoot_cmd_daemon))
        fault->comm_fault_flags |= APP_COMM_FAULT_COMMAND_OFFLINE;
    if (!command_valid)
        fault->comm_fault_flags |= APP_COMM_FAULT_INVALID_COMMAND;
    // 电机位 1/2/3 分别对应左摩擦轮、右摩擦轮、拨弹轮。
    if (MotorIsOffline(friction_l->daemon, friction_l->motor_can_instance))
        fault->motor_offline_flags |= MOTOR_1_OFFLINE;
    if (MotorIsOffline(friction_r->daemon, friction_r->motor_can_instance))
        fault->motor_offline_flags |= MOTOR_2_OFFLINE;
    if (!DMMotorIsFeedbackValid(loader))
        fault->motor_offline_flags |= MOTOR_3_OFFLINE;
    if (AppFaultUpdate(shoot_cmd_daemon, fault) != 0)
    {
        loader_remaining_angle = 0.0f;
        last_load_mode = LOAD_STOP;
        if (friction_l != NULL) DJIMotorStop(friction_l);
        if (friction_r != NULL) DJIMotorStop(friction_r);
        DMMotorStop(loader);
        // CMD 会因拨盘失能下发 SHOOT_OFF，硬件使能恢复不能依赖 SHOOT_ON。
        if (fault->comm_fault_flags == APP_COMM_FAULT_NONE)
            DMMotorRequestEnable(loader);
        ShootPublishLoaderDebug();
        PubPushMessage(shoot_pub, &shoot_feedback_data);
        return;
    }

    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        loader_remaining_angle = 0.0f;
        last_load_mode = LOAD_STOP;
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DMMotorStop(loader);
    }
    else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
    }

    if (shoot_cmd_recv.shoot_mode == SHOOT_ON)
    {
        const bool was_busy = loader_remaining_angle > 0.0f;
        if (was_busy)
        {
            float delta = loader->measure.position - loader_last_position;
            // MIT 位置编码跨越映射边界时，以配置的映射周期还原本次位移。
            if (delta > (DM_P_MAX - DM_P_MIN) * 0.5f)
                delta -= DM_P_MAX - DM_P_MIN;
            else if (delta < -(DM_P_MAX - DM_P_MIN) * 0.5f)
                delta += DM_P_MAX - DM_P_MIN;
            loader_remaining_angle += delta;
        }
        loader_last_position = loader->measure.position;

        // 定量拨弹锁存到完成；鼠标松开不取消，SHOOT_OFF 或故障立即取消。
        if (!was_busy)
        {
            if ((shoot_cmd_recv.load_mode == LOAD_1_BULLET ||
                 shoot_cmd_recv.load_mode == LOAD_3_BULLET) &&
                last_load_mode != shoot_cmd_recv.load_mode)
                loader_remaining_angle = PI2 * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE *
                    (shoot_cmd_recv.load_mode == LOAD_3_BULLET ? 3.0f : 1.0f);
            last_load_mode = shoot_cmd_recv.load_mode;
        }

        const bool finite_shot = loader_remaining_angle > 0.0f;
        const bool continuous = !was_busy &&
            (shoot_cmd_recv.load_mode == LOAD_BURSTFIRE || shoot_cmd_recv.load_mode == LOAD_REVERSE);
        if (finite_shot || continuous)
        {
            const float direction = !finite_shot && shoot_cmd_recv.load_mode == LOAD_REVERSE ? 1.0f : -1.0f;
            const float rate = finite_shot ? LOADER_FIXED_SHOT_RATE : shoot_cmd_recv.shoot_rate;
            const float speed = float_constrain(rate * PI2 *
                REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE, 0.0f, LOADER_MAX_SPEED_RAD_S);
            DMMotorSetMITRef(loader, 0.0f, direction * speed, 0.0f, LOADER_MIT_KD, 0.0f);
            DMMotorEnable(loader);
        }
        else
        {
            /* SHOOT_ON 下采用 MIT 零速纯阻尼主动刹停（Kp=0 不堵转），急停/故障仍由 DMMotorStop 卸力 */
            DMMotorSetMITRef(loader, 0.0f, 0.0f, 0.0f, LOADER_BRAKE_KD, 0.0f);
            DMMotorEnable(loader);
        }
    }

    // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        // 根据收到的弹速设置设定摩擦轮电机参考值,需实测后填入
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            DJIMotorSetRef(friction_l, 4000);
            DJIMotorSetRef(friction_r, 4000);
            break;
        case SMALL_AMU_18:
            DJIMotorSetRef(friction_l, 4000);
            DJIMotorSetRef(friction_r, 4000);
            break;
        case SMALL_AMU_30:
            DJIMotorSetRef(friction_l, 4000);
            DJIMotorSetRef(friction_r, 4000);
            break;
        default: // 弹速未配置时保持关闭
            DJIMotorSetRef(friction_l, 28000);
            DJIMotorSetRef(friction_r, 28000);
            break;
        }
    }
    else // 关闭摩擦轮
    {
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
    }
    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    ShootPublishLoaderDebug();
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}
