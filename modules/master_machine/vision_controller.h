#ifndef VISION_CONTROLLER_H
#define VISION_CONTROLLER_H

#include <stdint.h>
#include "master_process.h"

/**
 * @brief 视觉开火策略选择。
 */
typedef enum
{
    VISION_FIRE_POLICY_MODE2_LEVEL = 0, /* 仅 mode == 2 时拉高 fire_active（电平连发） */
    VISION_FIRE_POLICY_MODE12_BURST,    /* mode == 1 或 2 均拉高 fire_active（持续连发） */
    VISION_FIRE_POLICY_MODE2_EDGE,      /* mode 进入 2 的上升沿产生单周期 fire_edge_trigger（适合定量单发/三连发） */
} Vision_Fire_Policy_e;

/**
 * @brief 自瞄控制解算参数配置（全部采用显式物理单位，与具体电机型号解耦）。
 */
typedef struct
{
    float yaw_dir;             /* 视觉世界系 yaw 到云台 Yaw 反馈的方向系数（默认 +1.0f） */
    float pitch_dir;           /* 视觉世界系 pitch 到云台 Pitch 反馈的方向系数（MC02 默认 +1.0f） */
    float control_timeout_ms;  /* 视觉控制帧有效期上限，ms（默认 50.0f） */
    float yaw_max_step_deg;    /* 单帧最短路径 yaw 角差限幅，deg（默认 90.0f） */
    float yaw_deadband_deg;    /* yaw 误差死区，deg（默认 0.0f） */
    float pitch_min_deg;       /* 云台 Pitch 软件限位下限，deg（默认 -15.0f） */
    float pitch_max_deg;       /* 云台 Pitch 软件限位上限，deg（默认 +15.0f） */
    float yaw_speed_ff_gain;   /* yaw 速度前馈无量纲增益（默认 1.0f） */
    float pitch_speed_ff_gain; /* pitch 速度前馈无量纲增益（默认 1.0f） */
    float yaw_acc_ff_gain;     /* yaw 角加速度前馈无量纲增益（默认 1.0f） */
    float pitch_acc_ff_gain;   /* pitch 角加速度前馈无量纲增益（默认 1.0f） */
    float yaw_fire_inhibit_deg; /* Yaw 跟踪误差超过该阈值禁止自动开火，deg（<=0 表示关闭门控，默认 0.0f） */
    float yaw_fire_resume_deg;  /* 禁火后回落到该阈值以内恢复允许开火，deg（默认 0.0f，自动夹至 [0, inhibit]） */
    Vision_Fire_Policy_e fire_policy;
} Vision_Controller_Config_s;

/**
 * @brief 调用方每周期注入的云台状态与权限门控输入。
 */
typedef struct
{
    uint32_t now_ms;              /* 当前 HAL_GetTick() 毫秒时间戳 */
    uint8_t allow_control;        /* 允许自瞄接管门控（例如 deployed && yaw_allowed && pitch_allowed） */
    uint8_t vision_online;        /* 视觉链路在线标志（使用 UpdateFromMaster 时自动填充） */
    float current_yaw_single_deg; /* 云台 IMU 单圈 Yaw，范围 [-180, 180]，deg */
    float current_yaw_total_deg;  /* 云台 IMU 多圈连续 YawTotalAngle，deg */
    float current_pitch_deg;      /* 云台当前俯仰角反馈，deg */
    uint8_t yaw_limit_enable;     /* 可选：1 启用多圈 Yaw 软件限位，0 无限滑环旋转 */
    float yaw_min_deg;            /* 仅 yaw_limit_enable != 0 时生效，deg */
    float yaw_max_deg;            /* 仅 yaw_limit_enable != 0 时生效，deg */
} Vision_Gimbal_Feedback_s;

/**
 * @brief 自瞄控制解算单周期输出（可直接对接 robot_cmd 与达妙电机前馈通道）。
 */
typedef struct
{
    uint8_t tracking_valid;     /* 1 表示本周期处于有效视觉目标跟踪 */
    float yaw_target_deg;       /* 多圈连续 Yaw 目标角，deg */
    float pitch_target_deg;     /* 已限幅 Pitch 目标角，deg */
    float yaw_speed_ff_rad_s;   /* Yaw 速度前馈，rad/s（触及边界向外推时自动清零） */
    float pitch_speed_ff_rad_s; /* Pitch 速度前馈，rad/s（触及边界向外推时自动清零） */
    float yaw_acc_ff_rad_s2;    /* Yaw 角加速度前馈，rad/s^2（触及边界向外推时自动清零） */
    float pitch_acc_ff_rad_s2;  /* Pitch 角加速度前馈，rad/s^2（触及边界向外推时自动清零） */
    uint8_t friction_on;        /* 允许接管期间请求摩擦轮预转 */
    uint8_t fire_active;        /* 电平开火允许标志（按 fire_policy 生成） */
    uint8_t fire_edge_trigger;  /* mode 进入 2 的上升沿单周期触发脉冲（已防历史事件补射） */
} Vision_Ctrl_Output_s;

/**
 * @brief 云台板内自瞄前馈话题（不放入 robot_def.h，保持双板 24/71B 协议 ABI 零变动）。
 */
#define GIMBAL_VISION_FF_TOPIC "gimbal_vision_ff"

typedef struct
{
    uint8_t active;
    float yaw_speed_ff_rad_s;
    float yaw_acc_ff_rad_s2;
    float pitch_speed_ff_rad_s;
    float pitch_acc_ff_rad_s2;
} Gimbal_Vision_FF_s;

/**
 * @brief 独立无全局状态的自瞄控制解算实例。
 */
typedef struct
{
    Vision_Controller_Config_s cfg;
    uint8_t active;
    uint8_t frame_seen;
    uint8_t had_tracking;
    uint8_t fire_seq_ready;
    uint8_t yaw_fire_inhibited;
    uint32_t last_frame_id;
    uint32_t seen_fire_seq;
    float hold_yaw_deg;
    float hold_pitch_deg;
} VisionControllerInstance;

/**
 * @brief 返回适配折叠云台步兵 MC02 默认参数的自瞄配置。
 */
Vision_Controller_Config_s VisionControllerDefaultConfig(void);

/**
 * @brief 初始化自瞄控制解算实例（cfg 为 NULL 时采用默认配置）。
 */
void VisionControllerInit(VisionControllerInstance *inst, const Vision_Controller_Config_s *cfg);

/**
 * @brief 显式复位内部跟踪状态并将保持姿态同步到给定当前角度。
 */
void VisionControllerReset(VisionControllerInstance *inst, float current_yaw_total_deg, float current_pitch_deg);

/**
 * @brief 纯输入输出单步解算：根据云台反馈与视觉帧快照生成本周期云台目标、前馈与火控输出。
 */
void VisionControllerStep(VisionControllerInstance *inst,
                          const Vision_Gimbal_Feedback_s *fb,
                          const Vision_Recv_Data_s *frame,
                          uint32_t frame_id,
                          uint32_t rx_tick_ms,
                          const Vision_Fire_Event_s *fire_event,
                          Vision_Ctrl_Output_s *out);

/**
 * @brief 一站式便捷接口：自动读取 master_process 在线状态与无撕裂开火快照并执行解算。
 */
void VisionControllerUpdateFromMaster(VisionControllerInstance *inst,
                                      const Vision_Gimbal_Feedback_s *fb,
                                      Vision_Ctrl_Output_s *out);

#endif /* VISION_CONTROLLER_H */
