# 底盘速度采集测试分支

云台分支：`codex/gimbal-speed-test`，基于本地 `main`（`109bcc2`）。
配套底盘分支：`codex/chassis-feedback-test`，基于底盘本地 `main`（`efa58a5`），增加串口反馈，并按后续要求接入简单固定阻力前馈。

## 遥控规则

| 输入 | 行为 |
| --- | --- |
| 左开关下档 | 折叠，保留原折叠控制：右杆平移、左横杆底盘旋转 |
| 左开关中/上档 | 请求展开；不再选择图传控制，也不要求图传在线 |
| 展开完成后的右开关任意档 | `CHASSIS_NO_FOLLOW`；右上档仍承担原动作故障的零力矩确认 |
| 展开完成后的左竖杆 `>300` / `<-300` | 有符号速度设定值增加 / 减少 `50 mm/s` |
| 左竖杆保持偏移或直接从一端移到另一端 | 不重复调速；需回到 `[-300,300]` 才能再次触发 |
| 展开完成后的右竖杆 `>0` / `<0` | 发送 `vx=+abs(设定值)` / `vx=-abs(设定值)` |
| 展开完成后的右竖杆 `=0` | 发送 `vx=0`，保留设定值 |

速度设定值上电为 `0 mm/s`，允许正负；折叠、拨轮急停及遥控失联均保留该设定值。调速仅在展开完成且控制已放行时生效。右竖杆采用 DBUS 原始偏移值，没有额外死区：`+1/-1` 即输出完整设定速度，也没有新增速度上限。左横杆和左竖杆不再改变展开态云台 Yaw/Pitch 目标，原目标重同步、折叠动作及故障仲裁继续执行。

所有最终 `CHASSIS_NO_FOLLOW` 命令均发送 `offset_angle=0`、`vy=0`；底盘继续运行 `main` 的坐标变换，因此该命令不会旋转出横向速度。折叠态继续发送原机械偏角。折叠/展开过渡期间平移与旋转速度均归零，形态请求与反馈均达到完成态后才启用对应控制，避免两种摇杆映射在过渡时造成突然反向。

## 采集与验证

底盘 UART7 保留 21 项 JustFloat 布局：LF、RF、LB、RB 各四项 `target_rpm/actual_rpm/error_rpm/current`，随后为 `timestamp_ms/seq/chassis_mode/chassis_cmd_recv.vx/received_vx_copy`。最后两项相同，均为实际收到的命令（`mm/s`），不是右杆回中时仍保留的云台速度设定值。电流为 DJI 原始单位，按现有电机反转标志归一化一次；完整通道定义见底盘 `application/chassis/chassis.md`。

主机回归命令：`python tests/run_host_tests.py`。
固件构建命令：`mingw32-make -j8 BUILD_DIR=build/gimbal_speed_test`。
测试覆盖实际 CMD/DBUS/折叠控制实现；尚未烧录或进行实车采样。

本次两板固件均构建成功。底盘完整主机测试通过；云台新增调速、方向/回中、跨形态及急停/失联设定值保留、VT02/VT03 输入隔离、折叠动作测试通过，跨板底盘、发射、两板 DJI/DBUS/队列及协议测试也通过。云台完整 runner 仍在既有 `tests/referee_heat_test.c:124` 失败：该旧断言将 27 字节 legacy 状态帧视为无效，底盘 `main` 解析器已支持该格式；相关测试和解析器均与本地 `main` 一致，本次未修改。底盘自身同时覆盖 legacy 和新格式的解析测试通过。

验证日志位于云台 `build/test_control_speed.log`、`build/test_control_remaining.log`、`build/test_control_remaining_modules.log`、`build/gimbal_speed_firmware.log`，底盘 `build/feedback_host.log`、`build/feedback_firmware.log`。本次未修改遥控发射速率；旧基线中的图传控制用例还存在期望遥控速率 `8`、实际代码 `18` 的不一致，新测试按该分支取消图传选择后的行为核验原遥控速率。

底盘旧 `codex/chassis-step-test` 未提交内容保留在同级 `folding-gimbal_infantry-chassis-step-test-preserved` 工作树，并保留对应 Git stash。后续按要求将简单固定前馈及四轮暂定参数迁入反馈测试分支（DJI 原始单位：LF 514.6152、RF 500.7623、LB 355.9019、RB 412.2437）；仅对应当前测试地面和装配条件，不是官方地胶标定。本地阶跃控制和高配版没有迁入；完整来源见底盘 `application/chassis/chassis.md`。
