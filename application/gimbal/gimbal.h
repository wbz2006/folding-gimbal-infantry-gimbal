#ifndef GIMBAL_H
#define GIMBAL_H

/**
 * @brief 云台 Yaw 轴只读调试快照（供本地遥测诊断使用，不改变双板 robot_def.h ABI）。
 */
typedef struct
{
    float angle_pid_out;
    float speed_pid_out;
    float yaw_speed_ff;
    float yaw_torque_ff;
    float torque_meas;
} Gimbal_Yaw_Debug_s;

/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();

/**
 * @brief 云台任务
 * 
 */
void GimbalTask();

/**
 * @brief 获取云台 Yaw 电机与前馈的只读调试快照。
 */
void GimbalGetYawDebugSnapshot(Gimbal_Yaw_Debug_s *out);

#endif // GIMBAL_H