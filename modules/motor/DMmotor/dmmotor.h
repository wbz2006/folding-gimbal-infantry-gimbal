/**
 * @file dmmotor.h
 * @brief 达妙 DM4310 电机驱动接口。
 *
 * @details
 * 本驱动提供两种可按电机实例分别选择的周期控制模式：
 * - DMMOTOR_CONTROL_EXTERNAL_IMPEDANCE：外部 IMU 阻抗控制，只发送 MIT 力矩项。
 * - DMMOTOR_CONTROL_MIT：直接发送 MIT 位置、速度、刚度、阻尼和力矩前馈。
 *
 * @note DMMotorControl() 会依据每个电机的控制模式统一分发。
 *       DMMotorMITControl() 仅作为兼容旧调用方式保留，通常不需要调用。
 */
#ifndef DMMOTOR_H
#define DMMOTOR_H

#include <stdint.h>

#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "daemon.h"

/** @brief 最多注册的达妙电机数量。 */
#define DM_MOTOR_CNT 4
#define DM_MOTOR_ENABLE_RETRY_MS 100U

/** @brief MIT 位置映射下限，单位 rad。 */
#define DM_P_MIN (-3.141593f)
/** @brief MIT 位置映射上限，单位 rad。 */
#define DM_P_MAX (3.141593f)
/** @brief MIT 速度映射下限，单位 rad/s。 */
#define DM_V_MIN (-30.0f)
/** @brief MIT 速度映射上限，单位 rad/s。 */
#define DM_V_MAX (30.0f)
/** @brief 保留原有速度指令限幅，独立于 VMAX 映射量程，单位 rad/s。 */
#define DM_V_LIMIT (20.94f)
/** @brief MIT 力矩映射下限，单位 N*m。 */
#define DM_T_MIN (-12.5f)
/** @brief MIT 力矩映射上限，单位 N*m。 */
#define DM_T_MAX (12.5f)
/** @brief DM4310 的 TMAX 映射量程，需与电机端设置一致，单位 N*m。 */
#define DM4310_T_MAX (10.0f)
/** @brief 保留原有 DM4310 力矩指令限幅，独立于 TMAX 映射量程，单位 N*m。 */
#define DM4310_TORQUE_LIMIT (7.0f)
/** @brief MIT 位置刚度映射下限。 */
#define DM_KP_MIN (0.0f)
/** @brief MIT 位置刚度映射上限。 */
#define DM_KP_MAX (500.0f)
/** @brief MIT 速度阻尼映射下限。 */
#define DM_KD_MIN (0.0f)
/** @brief MIT 速度阻尼映射上限。 */
#define DM_KD_MAX (5.0f)

/**
 * @brief 达妙电机周期控制模式。
 */
typedef enum
{
    DMMOTOR_CONTROL_EXTERNAL_IMPEDANCE = 0, /**< 外部 IMU 阻抗控制。 */
    DMMOTOR_CONTROL_MIT,                    /**< DM 内部 MIT 位置速度环控制。 */
} DMMotor_Control_Mode_e;

/**
 * @brief 达妙电机反馈测量值。
 */
typedef struct
{
    uint8_t id;             /**< 电机反馈 ID。 */
    uint8_t state;          /**< 电机状态字。 */
    float velocity;         /**< 电机速度，单位 rad/s。 */
    float last_position;    /**< 上一次位置反馈，单位 rad。 */
    float position;         /**< 当前电机位置，单位 rad。 */
    float control_position; /**< 外部位置闭环反馈；配置中心后映射到中心 ±π，单位 rad。 */
    float angle_single_round; /**< 当前单圈角度，单位 degree，范围为 [0, 360)。 */
    float torque;           /**< 当前反馈力矩，单位 N*m。 */
    float T_Mos;            /**< MOS 温度。 */
    float T_Rotor;          /**< 转子温度。 */
    int32_t total_round;    /**< 预留总圈数计数。 */
} DM_Motor_Measure_s;

/**
 * @brief MIT 控制报文的编码后字段。
 *
 * @note 该结构体只应由驱动内部填充，应用层应使用 DMMotor_MIT_Config_s。
 */
typedef struct
{
    uint16_t position_des;  /**< 16 bit 目标位置编码。 */
    uint16_t velocity_des;  /**< 12 bit 目标速度编码。 */
    uint16_t torque_des;    /**< 12 bit 力矩编码。 */
    uint16_t Kp;            /**< 12 bit 位置刚度编码。 */
    uint16_t Kd;            /**< 12 bit 速度阻尼编码。 */
} DMMotor_Send_s;

/**
 * @brief MIT 控制参数，应用层使用物理量配置。
 */
typedef struct
{
    float position_des;     /**< 电机轴目标位置，单位 rad。 */
    float velocity_des;     /**< 电机轴目标速度，单位 rad/s。 */
    float torque_des;       /**< 力矩前馈，单位 N*m。 */
    float kp;               /**< MIT 位置刚度。 */
    float kd;               /**< MIT 速度阻尼。 */
} DMMotor_MIT_Config_s;

/**
 * @brief 达妙电机实例。
 */
typedef struct
{
    DM_Motor_Measure_s measure;                 /**< 电机反馈测量值。 */
    Motor_Control_Setting_s motor_settings;     /**< 通用电机控制设置。 */

    PIDInstance current_PID;                    /**< 力矩/电流环 PID。 */
    PIDInstance speed_PID;                      /**< 速度环 PID。 */
    PIDInstance angle_PID;                      /**< 角度环 PID。 */

    float *other_angle_feedback_ptr;            /**< 外部角度反馈指针，常用于 IMU 角度。 */
    float *other_speed_feedback_ptr;            /**< 外部速度反馈指针，常用于 IMU 陀螺仪。 */
    float *speed_feedforward_ptr;               /**< 速度前馈指针。 */
    float *current_feedforward_ptr;             /**< 力矩/电流前馈指针。 */
    float pid_ref;                              /**< 外部多环 PID 参考输入。 */

    DMMotor_MIT_Config_s mit_config;            /**< MIT 控制参数配置。 */
    DMMotor_Send_s motor_send_mailbox;          /**< MIT 报文编码缓存。 */
    Motor_Type_e motor_type;                     /**< 电机型号，用于选择型号对应的MIT映射参数。 */
    /**
     * @brief 当前周期控制模式。
     *
     * @note 该成员对应用层开放。电机初始化后可以直接赋值，
     *       也可以调用 DMMotorSetControlMode() 修改。
     */
    DMMotor_Control_Mode_e control_mode;

    Motor_Working_Type_e stop_flag;             /**< 电机启停状态。 */
    uint8_t enable_requested;                   /**< 允许周期任务恢复硬件使能，可独立于控制输出。 */
    uint32_t enable_last_request;
    CANInstance *motor_can_instace;             /**< 绑定的 CAN 实例。 */
    DaemonInstance *motor_daemon;               /**< 反馈离线监测实例。 */
    volatile uint32_t feedback_bus_off_count;
    uint32_t lost_cnt;                          /**< 预留离线计数。 */
    float position_center;
    uint8_t position_center_enabled;
} DMMotorInstance;

/**
 * @brief 达妙电机模式命令。
 */
typedef enum
{
    DM_CMD_MOTOR_MODE = 0xfc,     /**< 使能电机，响应控制报文。 */
    DM_CMD_RESET_MODE = 0xfd,     /**< 失能/停止。 */
    DM_CMD_ZERO_POSITION = 0xfe,  /**< 将当前位置设为编码器零位。 */
    DM_CMD_CLEAR_ERROR = 0xfb     /**< 清除电机错误。 */
} DMMotor_Mode_e;

/**
 * @brief 注册并初始化达妙电机实例。
 *
 * @param config 通用电机初始化配置。
 * @return 初始化成功返回电机实例指针，失败返回 NULL。
 */
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config);

/**
 * @brief 初始化时配置有限行程电机的控制角度中心，单位 rad。
 * @note 机械行程须位于 center ±π 内。保留原始 position，仅映射 control_position；
 *       未调用时沿用原始反馈。该配置不恢复多圈计数，也不修改电机零点或 MIT 目标。
 */
void DMMotorSetPositionCenter(DMMotorInstance *motor, float center);

/**
 * @brief 清除达妙电机各PID环的运行状态，保留PID控制参数。
 *
 * @param motor 电机实例。
 */
void DMMotorResetPIDState(DMMotorInstance *motor);

/**
 * @brief 设置外部多环 PID 的参考输入。
 *
 * @param motor 电机实例。
 * @param ref 参考值，含义由 outer_loop_type 决定。
 */
void DMMotorSetRef(DMMotorInstance *motor, float ref);

/**
 * @brief 修改外层闭环类型。
 *
 * @param motor 电机实例。
 * @param close_loop_type 外层闭环类型。
 */
void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e close_loop_type);

/**
 * @brief 请求硬件使能并开启周期控制输出。
 *
 * @param motor 电机实例。
 */
void DMMotorEnable(DMMotorInstance *motor);

/**
 * @brief 请求周期任务恢复硬件使能，不更改软件启停标志。
 * @note 本接口不立即发送 CAN。周期任务仅对新鲜 state=0 反馈发送零控制帧并限频使能，
 *       收到 state=1 后停止重试；DMMotorStop/DMMotorDisable 撤销该请求。
 *
 * @param motor 电机实例。
 */
void DMMotorRequestEnable(DMMotorInstance *motor);

// 停止输出、撤销使能请求并发送驱动器失能命令；恢复时重新请求使能。
void DMMotorDisable(DMMotorInstance *motor);

/**
 * @brief 停止电机周期控制输出并撤销硬件使能请求。
 *
 * @param motor 电机实例。
 *
 * @note 停止状态下底层发送函数会发送 p/v/Kp/Kd/tau 全零报文。
 */
void DMMotorStop(DMMotorInstance *motor);

/**
 * @brief 将当前位置设为电机编码器零位。
 *
 * @param motor 电机实例。
 */
void DMMotorCaliEncoder(DMMotorInstance *motor);

/**
 * @brief 切换外部PID环使用的反馈来源。
 *
 * @param motor 电机实例。
 * @param loop 需要切换反馈来源的闭环，支持 ANGLE_LOOP 或 SPEED_LOOP。
 * @param type 反馈来源类型。
 */
void DMMotorChangeFeed(
    DMMotorInstance *motor,
    Closeloop_Type_e loop,
    Feedback_Source_e type);

/**
 * @brief 设置达妙电机的周期控制模式。
 *
 * @param motor 电机实例。
 * @param control_mode 周期控制模式。
 *
 * @note 新注册的电机默认使用 DMMOTOR_CONTROL_EXTERNAL_IMPEDANCE。
 *       该接口与直接修改 motor->control_mode 的效果相同；
 *       模式切换后仍由周期控制任务发送报文，不需要重新注册电机。
 */
void DMMotorSetControlMode(
    DMMotorInstance *motor,
    DMMotor_Control_Mode_e control_mode);

/**
 * @brief 配置物理量形式的MIT控制参数。
 *
 * @param motor 电机实例。
 * @param config MIT 控制参数配置。
 *
 * @note 当电机模式为 DMMOTOR_CONTROL_MIT 时，DMMotorControl() 会完整使用该配置。
 *       当电机模式为 DMMOTOR_CONTROL_EXTERNAL_IMPEDANCE 时，
 *       DMMotorControl() 只使用 torque_des 作为力矩前馈，p/v/Kp/Kd 会被置零发送。
 */
void DMMotorSetMITConfig(
    DMMotorInstance *motor,
    const DMMotor_MIT_Config_s *config);

/**
 * @brief 逐参数设置MIT控制参数，等价于构造DMMotor_MIT_Config_s后调用DMMotorSetMITConfig()。
 *
 * @param motor 电机实例。
 * @param position_des 电机轴目标位置，单位 rad。
 * @param velocity_des 电机轴目标速度，单位 rad/s。
 * @param kp MIT 位置刚度。
 * @param kd MIT 速度阻尼。
 * @param torque_ff 力矩前馈，单位 N*m。
 */
void DMMotorSetMITRef(
    DMMotorInstance *motor,
    float position_des,
    float velocity_des,
    float kp,
    float kd,
    float torque_ff);

/**
 * @brief 执行外部 IMU 阻抗控制。
 *
 * @note 根据每个电机的 control_mode 自动选择外部阻抗控制或 MIT 控制。
 *       正常情况下，电机任务只需要调用该函数一次。
 */
void DMMotorControl(void);

/**
 * @brief 兼容接口：仅执行 MIT 模式电机控制。
 *
 * @note 旧代码可以使用该接口单独发送 MIT 模式电机。
 *       使用统一的 DMMotorControl() 时不要再调用该接口，否则 MIT 电机会重复发送。
 */
void DMMotorMITControl(void);

uint8_t DMMotorIsFeedbackValid(DMMotorInstance *motor);

#endif /* DMMOTOR_H */
