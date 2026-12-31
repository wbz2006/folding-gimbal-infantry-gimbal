/**
 * @file robot_cmd.c
 * @brief 机器人控制中枢(CMD)应用：采集遥控输入、汇总各应用反馈，
 *        仲裁底盘/云台/发射的控制权限，并统一处理急停与恢复。
 *
 * @details
 * 云台板数据流：
 * - 输入：遥控器(DBUS)、图传键鼠(USART1)、云台/发射反馈、底盘反馈(板间 CAN)；
 * - 输出："gimbal_cmd" / "shoot_cmd" 消息和底盘命令(板间 CAN)。
 *
 * 折叠云台仲裁要点：本地形态请求(gimbal_request_mode)与云台反馈的形态
 * 共同决定底盘/Yaw/Pitch/发射权限(反馈滞后一周期，故两侧同时检查)；
 * 遥控失联或拨轮急停覆盖全部输出；其余故障分别仲裁，恢复后自动放行。
 */
// app
#include "robot_def.h"
#include "robot_cmd.h"
#include "gimbal.h"
// module
#include "remote_control.h"
#include "vtx_control.h"
#include "heat_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "vision_controller.h"
#include "vision_telemetry.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "user_lib.h"
#include "daemon.h"
#include <stdbool.h>
#include <math.h>
#include <string.h>

/* 自瞄测试分支：固定请求展开态（避免机械折叠位压断 USB 线），正式合并回主线时可设为 0 恢复折叠。 */
#ifndef VISION_TEST_FORCE_DEPLOY
#define VISION_TEST_FORCE_DEPLOY 1U
#endif
/* 台架无裁判系统时允许遥控左上档自瞄按默认射频测试开火；正式上场/合并主线前必须设为 0U（无裁判数据一律由热控停射）。 */
#ifndef VISION_TEST_BYPASS_HEAT_WHEN_INVALID
#define VISION_TEST_BYPASS_HEAT_WHEN_INVALID 1U
#endif
#ifndef VISION_AUTO_FIRE_DEFAULT_RATE
#define VISION_AUTO_FIRE_DEFAULT_RATE 11.0f
#endif

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static RC_ctrl_t *rc_data; // 遥控器数据,初始化时返回
static Vtx_Ctrl_t *vtx_data;

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Subscriber_t *shoot_loader_dbg_sub;   // 拨弹盘实测观测订阅者
static Shoot_Loader_Debug_s shoot_loader_dbg_recv;
static DaemonInstance *gimbal_feedback_daemon, *shoot_feedback_daemon;
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息
static HeatControlInstance heat_control;
static Publisher_t *heat_data_pub;
static VisionControllerInstance vision_ctrl;
static Publisher_t *gimbal_vision_ff_pub;
static Gimbal_Vision_FF_s gimbal_vision_ff_send;
static Vision_Ctrl_Output_s vision_last_out;
static bool vision_aim_last;
static bool dbus_estop_latched;

#ifdef GIMBAL_BOARD
static bool chassis_link_valid; // 底盘板 CAN 链路(含数据新鲜度检查)是否有效
#endif
#ifdef ONE_BOARD
static DaemonInstance *chassis_feedback_daemon;
#endif
static bool yaw_input_last;         // 上一周期是否允许 Yaw 输入，用于检测权限边沿
static bool yaw_target_initialized; // 是否已完成首次 Yaw 目标与反馈同步
static bool shape_complete_last;    // 上一周期形态是否为完成态，用于检测完成边沿
static App_Fault_s cmd_fault;
static Robot_Status_e robot_state; // 机器人整体工作状态

static chassis_mode_e normal_chassis_mode;       // 用户选择的正常底盘模式
static gimbal_request_mode_e gimbal_request_mode; // 云台形态请求，在最终仲裁阶段写入发送结构体

/**
 * @brief CMD 应用初始化：遥控器、消息收发、反馈守护与板间通信。
 *
 * 初始形态请求为折叠；底盘不跟随、机器人状态 STOP。
 * 输入有效后按各应用健康状态分别放行。
 */
void RobotCMDInit()
{
    rc_data = RemoteControlInit(&huart5);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    vtx_data = VtxControlInit(&huart1, VTX_MODULE_TYPE);
    VisionInit(NULL);
    Vision_Controller_Config_s vision_cfg = VisionControllerDefaultConfig();
    vision_cfg.pitch_min_deg = PITCH_MIN_ANGLE;
    vision_cfg.pitch_max_deg = PITCH_MAX_ANGLE;
    vision_cfg.fire_policy = VISION_FIRE_POLICY_MODE2_LEVEL;
    /* 2026-12-31 自旋装甲板实测：上位机 MPC 切板 acc_ff 峰值达 ±50 rad/s^2 且 38% 与追赶方向反向，先置 0 禁用 */
    vision_cfg.yaw_acc_ff_gain = 0.0f;
    /* 2026-12-31 2.5m 小陀螺火控实测：装甲板半宽约 1.55deg（偏角投影 1.25~1.4deg），收紧 Yaw 误差迟滞禁火门控 */
    vision_cfg.yaw_fire_inhibit_deg = 1.5f;
    vision_cfg.yaw_fire_resume_deg = 1.0f;
    VisionControllerInit(&vision_ctrl, &vision_cfg);

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_vision_ff_pub = PubRegister(GIMBAL_VISION_FF_TOPIC, sizeof(Gimbal_Vision_FF_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_loader_dbg_sub = SubRegister(SHOOT_LOADER_DBG_TOPIC, sizeof(Shoot_Loader_Debug_s));
    memset(&shoot_loader_dbg_recv, 0, sizeof(shoot_loader_dbg_recv));
    heat_data_pub = PubRegister(HEAT_CONTROL_DATA_TOPIC, sizeof(HeatControlData_s));
    HeatControlInit(&heat_control, NULL);
    Daemon_Init_Config_s feedback_daemon_config = {
        .reload_count = DAEMON_COUNT_FROM_MS(APP_FEEDBACK_TIMEOUT_MS),
        .require_first_reload = 1,
    };
    gimbal_feedback_daemon = DaemonRegister(&feedback_daemon_config);
    shoot_feedback_daemon = DaemonRegister(&feedback_daemon_config);

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
    chassis_feedback_daemon = DaemonRegister(&feedback_daemon_config);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    // 板间通信：云台发 0x312 / 收 0x311；收发长度与两侧共用结构体严格一致
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .daemon_count = DAEMON_COUNT_FROM_MS(APP_FEEDBACK_TIMEOUT_MS),
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = 0.0f;
    gimbal_cmd_send.yaw = 0;
    gimbal_cmd_send.gimbal_mode = GIMBAL_IMU_MODE;  // 云台闭环控制模式
#if VISION_TEST_FORCE_DEPLOY
    gimbal_cmd_send.request_mode = GIMBAL_REQUEST_DEPLOY;
#else
    gimbal_cmd_send.request_mode = GIMBAL_REQUEST_FOLD;
#endif
    chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    chassis_cmd_send.wz = 0;

    normal_chassis_mode = CHASSIS_NO_FOLLOW;
    gimbal_request_mode = gimbal_cmd_send.request_mode;
    memset(&gimbal_vision_ff_send, 0, sizeof(gimbal_vision_ff_send));
    memset(&vision_last_out, 0, sizeof(vision_last_out));
    vision_aim_last = false;
    dbus_estop_latched = false;
    robot_state = ROBOT_STOP;
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    chassis_cmd_send.offset_angle = theta_format(
        gimbal_fetch_data.yaw_motor_single_round_angle - GIMBAL_YAW_MECHANICAL_CENTER_DEG);
}

/**
 * @brief 对云台角度进行软件限位，防止超出机械边界(硬截断)
 *        目前仅对 pitch 做限幅，yaw 可无限旋转
 */
static void GimbalPitchAngleLimit()
{
    gimbal_cmd_send.pitch = float_constrain(gimbal_cmd_send.pitch, PITCH_MIN_ANGLE, PITCH_MAX_ANGLE);
}

/**
 * @brief 控制输入为遥控器时的模式和控制量设置。
 *
 */
static void RemoteControlSet(void)
{
    const uint8_t left_switch = rc_data[TEMP].rc.switch_left;
    const uint8_t right_switch = rc_data[TEMP].rc.switch_right;
#if VISION_TEST_FORCE_DEPLOY
    gimbal_request_mode = GIMBAL_REQUEST_DEPLOY;
#else
    if (switch_is_down(left_switch))
        gimbal_request_mode = GIMBAL_REQUEST_FOLD;
    else if (switch_is_mid(left_switch) || switch_is_up(left_switch))
        gimbal_request_mode = GIMBAL_REQUEST_DEPLOY;
#endif
    if (switch_is_up(right_switch))
        normal_chassis_mode = CHASSIS_NO_FOLLOW;
    else if (switch_is_mid(right_switch))
        normal_chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    else if (switch_is_down(right_switch))
        normal_chassis_mode = CHASSIS_ROTATE;

    // 左上档固定为展开态 + 自瞄全自动开火，发射由视觉仲裁统一接管；其余档位由拨轮控制发射。
    if (switch_is_up(left_switch))
    {
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        shoot_cmd_send.shoot_rate = VISION_AUTO_FIRE_DEFAULT_RATE;
        return;
    }

    // 发射参数
    // 摩擦轮控制,拨轮向上打为负,向下为正
    if (rc_data[TEMP].rc.dial < -100) // 向上超过100,打开摩擦轮
        shoot_cmd_send.friction_mode = FRICTION_ON;
    else
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
    if (rc_data[TEMP].rc.dial < -200)
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
    // 调试用：遥控器连射固定 8 发/s，暂不参与热量控制。
    shoot_cmd_send.shoot_rate = 11;
}

static void VideoTransmissionControlSet(void)
{
    static const Bullet_Speed_e bullet_speeds[] = {SMALL_AMU_15, SMALL_AMU_18, SMALL_AMU_30};
    static const loader_mode_e load_modes[] = {LOAD_STOP, LOAD_1_BULLET, LOAD_3_BULLET, LOAD_BURSTFIRE};
    static const chassis_mode_e chassis_modes[] = {
        CHASSIS_ZERO_FORCE, CHASSIS_NO_FOLLOW, CHASSIS_FOLLOW_GIMBAL_YAW, CHASSIS_ROTATE,
    };
#if VISION_TEST_FORCE_DEPLOY
    gimbal_request_mode = GIMBAL_REQUEST_DEPLOY;
#endif
    shoot_cmd_send.bullet_speed = bullet_speeds[vtx_data->key_count[KEY_PRESS][Key_Z] % 3];
    shoot_cmd_send.load_mode = vtx_data->mouse.press_l ?
        load_modes[vtx_data->key_count[KEY_PRESS][Key_E] % 4] : LOAD_STOP;
    shoot_cmd_send.lid_mode = vtx_data->key_count[KEY_PRESS][Key_R] % 2 ? LID_CLOSE : LID_OPEN;
    shoot_cmd_send.friction_mode = vtx_data->key_count[KEY_PRESS][Key_F] % 2 ? FRICTION_ON : FRICTION_OFF;
    shoot_cmd_send.shoot_rate = 8;
    chassis_cmd_send.chassis_speed_buff = 40 + 20 * (vtx_data->key_count[KEY_PRESS][Key_C] % 4);
    normal_chassis_mode = chassis_modes[vtx_data->key_count[KEY_PRESS][Key_X] % 4];
}

const App_Fault_s *RobotCMDGetFault(void)
{
    return &cmd_fault;
}

static bool FaultActive(const App_Fault_s *fault)
{
    return fault->motor_offline_flags || fault->comm_fault_flags ||
           fault->imu_fault_flags || fault->control_fault_flags;
}

/**
 * @brief 云台反馈消息是否就绪：消息新鲜、角度为有限值且形态枚举在合法范围。
 */
static bool FeedbackReady(void)
{
    // 反馈健康标志仍上报，暂不作为控制启动条件。
    return DaemonIsOnline(gimbal_feedback_daemon) &&
           isfinite(gimbal_fetch_data.gimbal_imu_data.YawTotalAngle) &&
           isfinite(gimbal_fetch_data.yaw_motor_single_round_angle) &&
           isfinite(gimbal_fetch_data.yaw_motor_position_rad) &&
           gimbal_fetch_data.fold_state >= GIMBAL_FOLDED && gimbal_fetch_data.fold_state <= GIMBAL_DEPLOYED;
}

/**
 * @brief 发射反馈是否就绪(本地消息守护在线)。
 */
static bool ShootFeedbackReady(void)
{
    return DaemonIsOnline(shoot_feedback_daemon);
}

static bool StopRequired(bool vtx_online, bool rc_online)
{
    /* DBUS 拨轮急停保留最高优先级并锁存，避免拍急停后断开/关闭 DBUS 时被图传自动复活。 */
    return !(vtx_online || rc_online) || dbus_estop_latched ||
           (rc_online && rc_data[TEMP].rc.dial > 300);
}

/**
 * @brief 控制权限仲裁：综合图传高优先/遥控输入、就绪状态、折叠形态与视觉自瞄，生成本周期的
 *        云台/底盘/发射指令；未放行的控制量保持安全值。
 */
static void ArbitrateControlOutput(bool vtx_online, bool rc_online)
{
    const bool video_control = vtx_online;
    const bool rc_vision_mode = !video_control && rc_online &&
                                switch_is_up(rc_data[TEMP].rc.switch_left);
    const bool vision_aim_requested = video_control ?
                                      (vtx_data->mouse.press_r != 0U) : rc_vision_mode;
    const bool motion_input = vtx_online || rc_online;
    const bool enabled = INS_IsReady() && robot_state == ROBOT_READY;
    const bool gimbal_ready = FeedbackReady() &&
                              gimbal_fetch_data.action_fault_flags == GIMBAL_ACTION_FAULT_NONE;
    const bool shoot_ready = ShootFeedbackReady() && !FaultActive(&shoot_fetch_data.fault);
    // 请求与反馈共同仲裁，处理 CMD 先执行造成的一周期形态反馈滞后。
    const bool deployed = gimbal_request_mode == GIMBAL_REQUEST_DEPLOY &&
                          gimbal_fetch_data.fold_state == GIMBAL_DEPLOYED;
    const bool folded = gimbal_request_mode == GIMBAL_REQUEST_FOLD &&
                        gimbal_fetch_data.fold_state == GIMBAL_FOLDED;
    // 临时单向控制：底盘回包不参与放行，底盘自行处理命令失联和轮电机故障。
    const bool chassis_allowed = motion_input && enabled && gimbal_ready;
    const bool yaw_allowed = motion_input && enabled && gimbal_ready && deployed;
    const bool pitch_allowed = motion_input && enabled && gimbal_ready && deployed;
    const bool vision_aim_active = vision_aim_requested && yaw_allowed && pitch_allowed;
    gimbal_cmd_send.request_mode = gimbal_request_mode; // 本地形态请求直接下发
    // 动作故障保持本地停机；右上档才发送零力矩确认，不随普通故障自动重试。
    const bool action_waiting = DaemonIsOnline(gimbal_feedback_daemon) &&
                                gimbal_fetch_data.action_fault_flags != GIMBAL_ACTION_FAULT_NONE &&
                                !(rc_online && switch_is_up(rc_data[TEMP].rc.switch_right));
    gimbal_cmd_send.gimbal_mode = enabled && (gimbal_ready || action_waiting) ?
        GIMBAL_IMU_MODE : GIMBAL_ZERO_FORCE;
    chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    if (!enabled || !gimbal_ready)
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    if (chassis_allowed)
    {
        if (video_control)
        {
            chassis_cmd_send.vx = 3000.0f * (vtx_data->key[KEY_PRESS].s - vtx_data->key[KEY_PRESS].w);
            chassis_cmd_send.vy = 3000.0f * (vtx_data->key[KEY_PRESS].d - vtx_data->key[KEY_PRESS].a);
        }
        else
        {
            chassis_cmd_send.vy = 3.0f * (float)rc_data[TEMP].rc.rocker_r_;
            chassis_cmd_send.vx = -3.0f * (float)rc_data[TEMP].rc.rocker_r1;
        }
        if (folded)
        {
            chassis_cmd_send.chassis_mode = CHASSIS_FOLDED_ROTATE;
            if (!video_control)
                chassis_cmd_send.wz = float_constrain(
                    0.04f * (float)rc_data[TEMP].rc.rocker_l_, -4500.0f, 4500.0f);
        }
        else if (deployed)
            chassis_cmd_send.chassis_mode = normal_chassis_mode;
    }

    /* 始终推进自瞄控制器（未放行时自动复位并同步帧号与开火基线，杜绝退出/恢复时跳变或补射）。 */
    Vision_Gimbal_Feedback_s vision_fb = {
        .now_ms = HAL_GetTick(),
        .allow_control = vision_aim_active ? 1U : 0U,
        .vision_online = 0U,
        .current_yaw_single_deg = gimbal_fetch_data.gimbal_imu_data.Yaw,
        .current_yaw_total_deg = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle,
        .current_pitch_deg = gimbal_fetch_data.gimbal_imu_data.Pitch,
        .yaw_limit_enable = 0U,
        .yaw_min_deg = 0.0f,
        .yaw_max_deg = 0.0f,
    };
    Vision_Ctrl_Output_s vision_out;
    VisionControllerUpdateFromMaster(&vision_ctrl, &vision_fb, &vision_out);
    vision_last_out = vision_out;
    memset(&gimbal_vision_ff_send, 0, sizeof(gimbal_vision_ff_send));

    // Yaw 目标重同步(满足任一)：首次运行 / Yaw 权限边沿 / 进出自瞄边沿 / 系统禁用 / 形态完成边沿。
    if (FeedbackReady() && (!yaw_target_initialized || yaw_allowed != yaw_input_last ||
                            vision_aim_active != vision_aim_last || !enabled || !gimbal_ready ||
                            ((folded || deployed) && !shape_complete_last)))
    {
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        yaw_target_initialized = true;
    }
    // 进出自瞄边沿同步重同步 Pitch 到当前 IMU 姿态，杜绝退出自瞄瞬间残留旧视觉 Pitch 目标引发枪口阶跃。
    if (FeedbackReady() && vision_aim_active != vision_aim_last)
    {
        gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Pitch;
        GimbalPitchAngleLimit();
    }
    if (vision_aim_active)
    {
        gimbal_cmd_send.yaw = vision_out.yaw_target_deg;
        gimbal_cmd_send.pitch = vision_out.pitch_target_deg;
        GimbalPitchAngleLimit();
        if (vision_out.tracking_valid)
        {
            gimbal_vision_ff_send.active = 1U;
            gimbal_vision_ff_send.yaw_speed_ff_rad_s = vision_out.yaw_speed_ff_rad_s;
            gimbal_vision_ff_send.yaw_acc_ff_rad_s2 = vision_out.yaw_acc_ff_rad_s2;
            gimbal_vision_ff_send.pitch_speed_ff_rad_s = vision_out.pitch_speed_ff_rad_s;
            gimbal_vision_ff_send.pitch_acc_ff_rad_s2 = vision_out.pitch_acc_ff_rad_s2;
        }
        /* 遥控左上档全自动开火：视觉在线才预转摩擦轮，有效跟踪且 mode==2 时自动连发。 */
        if (rc_vision_mode)
        {
            shoot_cmd_send.friction_mode = VisionIsOnline() ? FRICTION_ON : FRICTION_OFF;
            shoot_cmd_send.load_mode = (vision_out.tracking_valid && vision_out.fire_active) ?
                                           LOAD_BURSTFIRE : LOAD_STOP;
            shoot_cmd_send.shoot_rate = VISION_AUTO_FIRE_DEFAULT_RATE;
        }
    }
    else
    {
        if (yaw_allowed) // 目标不做取模
            gimbal_cmd_send.yaw -= video_control ?
                (float)vtx_data->mouse.x / 660.0f * 10.0f : 0.001f * (float)rc_data[TEMP].rc.rocker_l_;
        if (pitch_allowed) // 仅部署态
        {
            gimbal_cmd_send.pitch += video_control ?
                (float)vtx_data->mouse.y / 660.0f * 10.0f : -0.0005f * (float)rc_data[TEMP].rc.rocker_l1;
            GimbalPitchAngleLimit();
        }
        else
            gimbal_cmd_send.pitch = 0.0f;
    }
    yaw_input_last = yaw_allowed;
    vision_aim_last = vision_aim_active;
    shape_complete_last = FeedbackReady() && (folded || deployed);
    // 折叠及过渡期间均禁用发射。
    if (!deployed || !motion_input || !enabled || !gimbal_ready || !shoot_ready)
    {
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    else
        shoot_cmd_send.shoot_mode = SHOOT_ON;
}

static void EmergencyHandler(bool vtx_online, bool rc_online)
{
    if (rc_online)
    {
        if (rc_data[TEMP].rc.dial > 300)
            dbus_estop_latched = true;
        else if (rc_data[TEMP].rc.dial <= 100)
            dbus_estop_latched = false;
    }
    memset(&cmd_fault, 0, sizeof(cmd_fault));
    if (!(vtx_online || rc_online))
        cmd_fault.control_fault_flags = APP_CONTROL_FAULT_REMOTE_OFFLINE;
    if (!FeedbackReady() || !ShootFeedbackReady())
        cmd_fault.comm_fault_flags = APP_COMM_FAULT_FEEDBACK_OFFLINE;
    robot_state = StopRequired(vtx_online, rc_online) ? ROBOT_STOP : ROBOT_READY;
}

/**
 * @brief 机器人核心控制任务，由 RobotTask() 以 200Hz 调用(必须高于视觉发送频率)。
 *
 * 每周期流程：拉取各应用反馈(底盘走板间 CAN) -> 单周期快照在线状态并复位瞬时输出
 * -> 遥控/图传输入解析 -> 急停判断与锁存 -> 分应用权限仲裁 -> 发布命令与发送视觉/采数帧。
 */
void RobotCMDTask()
{
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    if (SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data))
        DaemonReload(chassis_feedback_daemon);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    // 返回值同时表示链路与数据有效性，失联时清零反馈，避免继续使用陈旧数据
    chassis_link_valid = CANCommReceive(cmd_can_comm, &chassis_fetch_data);
    if (!chassis_link_valid)
    {
        memset(&chassis_fetch_data, 0, sizeof(chassis_fetch_data));
    }
#endif // GIMBAL_BOARD
    if (SubGetMessage(shoot_feed_sub, &shoot_fetch_data))
        DaemonReload(shoot_feedback_daemon);
    (void)SubGetMessage(shoot_loader_dbg_sub, &shoot_loader_dbg_recv);
    if (SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data))
        DaemonReload(gimbal_feedback_daemon);

    // 单周期一次性快照控制链路在线状态，杜绝周期内 TOCTOU 切换不一致。
    const bool vtx_online = VtxControlIsOnline() != 0U;
    const bool rc_online = RemoteControlIsOnline() != 0U;

    // 瞬时速度与发射瞬时指令每周期从安全初值生成，防止图传/遥控切换残留单发、三连发或旧弹速。
    chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0.0f;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.bullet_speed = BULLET_SPEED_NONE;
    shoot_cmd_send.shoot_rate = 0.0f;

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    if (FeedbackReady())
        CalcOffsetAngle();
    else
        chassis_cmd_send.offset_angle = 0.0f;
    if (vtx_online)
        VideoTransmissionControlSet();
    else if (rc_online)
        RemoteControlSet();

    EmergencyHandler(vtx_online, rc_online);
    ArbitrateControlOutput(vtx_online, rc_online);

    HeatControlData_s heat_data = {
        .current_heat = chassis_fetch_data.rest_heat,
        .heat_limit = chassis_fetch_data.heat_limit,
        .cooling_rate = chassis_fetch_data.cooling_rate,
        .valid = chassis_fetch_data.heat_valid,
    };
#ifdef ONE_BOARD
    heat_data.valid = heat_data.valid && DaemonIsOnline(chassis_feedback_daemon);
#endif
    PubPushMessage(heat_data_pub, &heat_data);
    const bool rc_vision_burst = !vtx_online && rc_online &&
                                 switch_is_up(rc_data[TEMP].rc.switch_left) &&
                                 shoot_cmd_send.load_mode == LOAD_BURSTFIRE;
#if VISION_TEST_BYPASS_HEAT_WHEN_INVALID
    const bool heat_managed_burst = (vtx_online && shoot_cmd_send.load_mode == LOAD_BURSTFIRE) ||
                                    (rc_vision_burst && heat_data.valid);
#else
    const bool heat_managed_burst = (vtx_online && shoot_cmd_send.load_mode == LOAD_BURSTFIRE) ||
                                    rc_vision_burst;
#endif
    const float heat_rate = HeatControlCalculate(&heat_control,
        shoot_cmd_send.shoot_mode == SHOOT_ON &&
        shoot_cmd_send.friction_mode == FRICTION_ON &&
        heat_managed_burst);
    if (heat_managed_burst)
        shoot_cmd_send.shoot_rate = heat_rate;

    // 推送消息和双板通信
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_vision_ff_pub, (void *)&gimbal_vision_ff_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);

    /* 无论是否急停/折叠，每周期统一发送 43B SP 姿态帧（USB）与 50Hz JustFloat 采数帧（UART7）。 */
    attitude_t ins_att = {0};
    float ins_q[4] = {0.0f};
    const uint8_t ins_ok = INS_GetFullSnapshot(&ins_att, ins_q);
    if (ins_ok)
        VisionSetIMUAltitude(ins_q, ins_att.Gyro);
    else
        VisionSetIMUAltitude(NULL, NULL);
    const float bullet_mps = (chassis_fetch_data.bullet_speed > BULLET_SPEED_NONE) ?
                                 (float)chassis_fetch_data.bullet_speed : 0.0f;
    VisionSetFlag(chassis_fetch_data.enemy_color, VISION_MODE_AIM, bullet_mps);
    VisionSend();

#if VISION_TELEMETRY_MODE == VISION_TELEMETRY_MODE_FIRE_DIAG
    Vision_Recv_Data_s rx_snap = {0};
    uint32_t rx_frame_id = 0U;
    uint32_t rx_tick_ms = 0U;
    (void)VisionGetTimedSnapshot(&rx_snap, &rx_frame_id, &rx_tick_ms);
    const uint32_t now_ms = HAL_GetTick();
    const uint8_t vis_online = VisionIsOnline();
    const uint8_t vis_flags = (uint8_t)((vis_online ? 1U : 0U) |
                                        (vision_aim_last ? 2U : 0U) |
                                        (vision_last_out.tracking_valid ? 4U : 0U) |
                                        (vision_last_out.fire_active ? 8U : 0U));
    const bool rc_vis_now = !vtx_online && rc_online &&
                            switch_is_up(rc_data[TEMP].rc.switch_left);
    const uint8_t ctrl_flags = (uint8_t)((vtx_online ? 1U : 0U) |
                                         (rc_online ? 2U : 0U) |
                                         (rc_vis_now ? 4U : 0U) |
                                         (robot_state == ROBOT_READY ? 8U : 0U));
    const float yaw_actual = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    const Vision_Fire_Diag_s fire_diag = {
        .timestamp_ms = (float)now_ms,
        .yaw_target_deg = gimbal_cmd_send.yaw,
        .yaw_actual_deg = yaw_actual,
        .yaw_err_deg = gimbal_cmd_send.yaw - yaw_actual,
        .yaw_vel_actual_rad_s = gimbal_fetch_data.gimbal_imu_data.Gyro[2],
        .vision_rx_mode = (float)rx_snap.mode,
        .vision_flags = (float)vis_flags,
        .ctrl_source_flags = (float)ctrl_flags,
        .shoot_load_mode = (float)shoot_cmd_send.load_mode,
        .shoot_rate_cmd = shoot_cmd_send.shoot_rate,
        .loader_stop_flag = (float)shoot_loader_dbg_recv.stop_flag,
        .loader_vel_des_rad_s = shoot_loader_dbg_recv.vel_des_rad_s,
        .loader_vel_meas_rad_s = shoot_loader_dbg_recv.vel_meas_rad_s,
        .loader_torque_meas_nm = shoot_loader_dbg_recv.torque_meas_nm,
        .vision_frame_age_ms = (rx_frame_id > 0U) ? (float)(now_ms - rx_tick_ms) : -1.0f,
        .vision_parse_ok_cnt = (float)vision_debug_parse_ok_cnt,
    };
    VisionTelemetryPollFireDiag(&fire_diag);
#elif VISION_TELEMETRY_MODE == VISION_TELEMETRY_MODE_YAW_DIAG
    Vision_Recv_Data_s rx_snap = {0};
    uint32_t rx_frame_id = 0U;
    uint32_t rx_tick_ms = 0U;
    (void)VisionGetTimedSnapshot(&rx_snap, &rx_frame_id, &rx_tick_ms);
    Gimbal_Yaw_Debug_s yaw_dbg = {0};
    GimbalGetYawDebugSnapshot(&yaw_dbg);
    const uint32_t now_ms = HAL_GetTick();
    const uint8_t vis_online = VisionIsOnline();
    const uint8_t flags = (uint8_t)((vis_online ? 1U : 0U) |
                                    (vision_aim_last ? 2U : 0U) |
                                    (vision_last_out.tracking_valid ? 4U : 0U) |
                                    (vision_last_out.fire_active ? 8U : 0U));
    const float yaw_actual = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    const Vision_Yaw_Diag_s yaw_diag = {
        .timestamp_ms = (float)now_ms,
        .yaw_target_deg = gimbal_cmd_send.yaw,
        .yaw_actual_deg = yaw_actual,
        .yaw_err_deg = gimbal_cmd_send.yaw - yaw_actual,
        .yaw_vel_actual_rad_s = gimbal_fetch_data.gimbal_imu_data.Gyro[2],
        .yaw_vel_ff_rad_s = gimbal_vision_ff_send.active ? gimbal_vision_ff_send.yaw_speed_ff_rad_s : 0.0f,
        .yaw_acc_ff_rad_s2 = gimbal_vision_ff_send.active ? gimbal_vision_ff_send.yaw_acc_ff_rad_s2 : 0.0f,
        .yaw_speed_ref_rad_s = yaw_dbg.angle_pid_out + yaw_dbg.yaw_speed_ff,
        .yaw_speed_pid_out_nm = yaw_dbg.speed_pid_out,
        .yaw_torque_ff_nm = yaw_dbg.yaw_torque_ff,
        .yaw_torque_meas_nm = yaw_dbg.torque_meas,
        .vision_rx_yaw_deg = rx_snap.yaw,
        .vision_rx_mode = (float)rx_snap.mode,
        .vision_flags = (float)flags,
        .vision_frame_age_ms = (rx_frame_id > 0U) ? (float)(now_ms - rx_tick_ms) : -1.0f,
        .vision_parse_ok_cnt = (float)vision_debug_parse_ok_cnt,
    };
    VisionTelemetryPollYawDiag(&yaw_diag);
#else
    Vision_Tx_Debug_s tx_dbg_copy;
    VisionGetTxDebugSnapshot(&tx_dbg_copy);
    VisionTelemetryPoll(ins_ok ? &ins_att : NULL, &tx_dbg_copy);
#endif
}
