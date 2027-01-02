# Generic Omni Infantry Gimbal：User 代码地图

目标`RM_F407_Generic_Omni_Infantry_Gimbal`，STM32F407 C板，APP地址0x08020000。中性种子在firmware/app，底盘是独立工程，不交叉引用User源码。

## 目录职责

| 目录 | 内容 |
|---|---|
| system | 启动清单和静态任务、阶段/OTA维护交接、系统时基、故障与低频维护 |
| service | 云台两轴、摩擦轮与拨盘、底盘跟随、实际角度换算及整机板间消息 |
| host | 上位机帧、单次查询、调参及升级请求 |
| device | 完整DJI/达妙电机、BMI088、DBUS、裁判、图传输入、LED、按键；不含HAL和板级引脚 |
| board | 具体硬件映射、HAL、SPI/GPIO事务、CAN原始帧与UART字节收发 |

System统一创建七个自定义任务；任务循环留在各自所有者。Board保留唯一CAN/UART发送任务，Service没有额外通信任务。CubeMX仍创建Spare占位。

## 业务文件

| 文件 | 职责 |
|---|---|
| service/task_control.* | Control_Task：等TIM7→输入解释→云台两轴与发射机构→实际姿态→底盘命令→电机提交→整机收发 |
| service/operator_command.* | DBUS解释为统一操作指令；长度1队列发布 |
| service/chassis_command.* | 平移坐标转换、跟随PD及最终底盘命令 |
| service/gimbal_control.* | 两轴绑定/参数、按轴私有状态、惯性Yaw PID与机械Pitch流程、小电脑绝对目标与遥控的输入来源选择；公开读取/setter |
| service/shooter_control.* | 三台电机绑定、转速目标和拨盘许可 |
| service/robot_kinematics.* | 安装参考、实测关节角/机械仰角/IMU航向换算、RobotState_t及私有姿态队列 |
| service/robot_link.* | 云台、底盘、小电脑的本端消息：0x100运动命令、0x300姿态、0x301自瞄目标与视觉发射许可、0x110..0x115裁判接收 |
| host/host_debug_exports.* | 变量目录、单次读值和RAM写入适配 |

```text
Control_Task每拍
  → OperatorCommand_Step：解释原始输入并发布统一操作指令
  → GimbalControl_Step：两轴反馈与控制
  → ShooterControl_Step：摩擦轮与拨盘速度控制
  → RobotKinematics_Step：实际姿态与关节速度发布
  → ChassisCommand_Step：坐标转换、跟随PD、生成底盘命令
  → 重读输出许可，提交CAN1/CAN2电机组
  → RobotLink_Send／RobotLink_Receive：周期末收发，接收结果供下一拍使用
```

航向目标保存在 GimbalYawControl 中。RobotLink_GetAutoAimTarget 从长度为 1 的队列复制最近的合法结果，云台控制、发射机构和调试接口分别读取，互不消耗数据。云台满足运行条件且目标有效、接收年龄小于 100 ms 时采用视觉绝对角。目标失效或过期后，遥控积分从最后的目标继续。裁判结果由 RobotLink_GetRefereeData 从独立队列复制，各类消息分别按原始 CAN 接收时间判断时效。

## 常改入口

| 要改的内容 | 从这里开始 |
|---|---|
| Yaw/Pitch 电机型号、CAN口、ID、方向、PID与限幅 | [gimbal_control.c](service/gimbal_control.c) 顶部的两轴配置 |
| 遥控按键、拨杆和摇杆映射 | [operator_command.c](service/operator_command.c) |
| 摩擦轮/拨盘CAN口、ID、方向、转速目标与拨盘许可 | [shooter_control.c](service/shooter_control.c) 顶部配置 |
| 跟随PD、平移映射与底盘指令 | [chassis_command.c](service/chassis_command.c) |
| 实际Yaw关节角、Pitch安装参考与姿态换算 | [robot_kinematics.c](service/robot_kinematics.c) |
| 板间报文或自瞄报文 | [robot_link.c](service/robot_link.c) |
| 自瞄接管时效、轴向符号与行程限幅 | [gimbal_control.h](service/gimbal_control.h) 的 GIMBAL_AIM_TIMEOUT_US 与 [gimbal_control.c](service/gimbal_control.c) 的 PitchControl_Step |
| 上位机变量和可调参数入口 | [host_debug_exports.c](host/host_debug_exports.c) |
| 设备启用与任务创建 | [system_startup.c](system/system_startup.c) |

新增运动业务从 [task_control.c](service/task_control.c) 的每拍顺序接入，通过 [dji_motor.h](device/dji_motor/dji_motor.h) 或 [dm_motor.h](device/dm_motor/dm_motor.h) 调用设备。大疆协议、反馈或组帧改dji_motor.c，达妙改transport_dm_motor.c；总线硬件、DMA或中断问题再看Board与.ioc。

文件职责与调度见[架构与开发说明](../../../docs/README.md)，具体线格式见[通信协议](../../../docs/protocol/README.md)。编译/离线通过与最新镜像实机验收分别记录。

## 摩擦轮与拨盘

DT7 左拨杆下档将摩擦轮和拨盘速度目标设为 0 RPM，反馈有效时保持速度环制动。中档只预转，上档请求拨盘。上电、遥控失联、退出维护或右拨杆 STOP 后，先读到一次下档才接收中/上档。右拨杆 STOP（下档）使云台、底盘停止，发射机构三台电机零输出并清除解锁；退出 STOP 后须重新读到左拨杆下档，再进入中/上档。两轮反馈新鲜、方向正确且各达到目标的 90% 时才允许拨盘转动。供弹条件撤销当拍，拨盘目标归零并清除供弹积分。继承旧版 50 °C 温度边界；拨盘自身反馈无效时撤销拨盘输出。右拨杆仍管云台和底盘模式。左拨杆是发射的第一道门；小电脑0x301的byte6 bit1是第二道门：本板收到合法帧且帧龄小于 100 ms 时1允许、0禁止拨盘，未收到或超时按小电脑离线处理。此时视觉限制解除，若上次收到的是禁止状态，其他条件仍满足时拨盘可能恢复转动。视觉禁止只停拨盘，摩擦轮仍按档位预转。

三台电机默认 M3508/C620、CAN2。摩擦轮 ID1/2 的转子目标为 +6500/−6500 RPM，拨盘 ID3 为 +2500 RPM。CAN2 命令组为 0x200，反馈分别为 0x201/0x202/0x203。速度环在转子侧运行，目标只做 RPM 到 rad/s 换算。拨盘 ID 在 [shooter_control.c](service/shooter_control.c) 顶部集中配置。当前 C620 公共库接受 ID1～4。

本版使用旧比赛代码的高速目标和达速比例。旧代码的裁判热量与弹速动态调节尚未接入本服务。

## 可用但未启用的设备

所有Device源码都已登记编译；增加业务时直接在本工程System初始化/创建所需任务，无需从种子迁移文件。当前运行任务保持原清单；VideoInput未启用，裁判UI未发送。安装方向/标定值在各自config_bmi088，不因公共实现同步而覆盖。Referee与VideoInput必须选择不同端口或择一启用，波特率先在.ioc配置并由CubeMX生成。

## DJI fixed-slot API

DJI Device uses dji_motor.c, dji_motor.h and dji_motor_config.h. Each Service initializes fixed CAN/M-or-GM/1..4 addresses, updates feedback and calculates through SetPidSpeed, SetPidPosition or SetEffort. task_control submits both buses once. Power participation is configured per motor; a 0 W board budget bypasses scaling. Submit optionally returns the current power result to its Service; only motor_test retains Deinit. See [the API contract](../../../docs/architecture/RM_F407_大疆电机库与调用契约_v0.1.md).
