# gimbal



## 工作流程

初始化pitch和yaw电机以及一个imu。订阅gimbal_cmd消息（来自robot_cmd）并发布gimbal_feed话题。

1. 从消息中心获取gimbal_cmd话题的消息
2. 根据消息中的控制模式进行模式切换，如果急停则关闭所有电机
3. 由设定的模式，进行电机反馈数据来源的切换，修改反馈数据指针，设置前馈控制数据指针等。
4. 设置反馈数据，包括yaw电机的绝对角度和imu数据
5. 推送反馈数据到gimbal_feed话题下

## PMAX 调整后的下 Pitch 坐标测量

所有 DM4310 的电机端参数与驱动同步为 PMAX=3.141593、VMAX=30、TMAX=10。
当前下 Pitch 实测目标为折叠 1.02 rad、展开 0.00 rad（展开位设零）。
程序沿用正常折叠、展开和控制逻辑。关闭遥控器后，沿用输入失联的零力流程，
云台三轴停止输出、不请求使能，同时继续接收位置反馈；失能状态会上报电机未就绪。

在调试器中观测 `lower_pitch_motor->measure.position`，单位 rad。分别记录机械折叠、展开位置，
并确认完整行程没有经过 ±π 跳变点；如需重选零位，将下 Pitch 工作区间中部设为零后重新测量。
`measure.control_position` 按控制区间中心映射，复核实测坐标时以原始 `position` 为准。
同时核对 `yaw_motor->measure.angle_single_round` 在物理正对底盘时的值，单位 degree。

实测后更新 `GIMBAL_FOLD_LOWER_PITCH_TARGET_RAD`、`GIMBAL_DEPLOY_LOWER_PITCH_TARGET_RAD`，
并重新编译；两目标之间的完整轨迹须位于同一个
`(-PMAX, PMAX)` 区间。此程序不会发送设置编码器零点的指令。
