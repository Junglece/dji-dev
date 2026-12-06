# Folding Omni Infantry Gimbal

目标`RM_F407_Folding_Omni_Infantry_Gimbal`，STM32F407 C板，APP地址0x08020000。中性种子在firmware/app，底盘是独立工程，不交叉引用User源码。

## 目录职责

| 目录 | 内容 |
|---|---|
| system | 启动清单和静态任务、阶段/OTA维护交接、系统时基、故障与低频维护 |
| service | Yaw、大臂和小臂控制、底盘跟随、实际角度换算、整机板间消息 |
| host | 上位机帧、查询/调参/升级请求、变量目录及遥测 |
| device | 完整DJI/达妙电机、BMI088、DBUS、裁判、图传输入、LED、按键；不含HAL和板级引脚 |
| board | 具体硬件映射、HAL、SPI/GPIO事务、CAN原始帧与UART字节收发 |

System统一创建七个自定义任务；任务循环留在各自所有者。Board保留唯一CAN/UART发送任务，Service没有额外通信任务。CubeMX仍创建Spare占位。

## 业务文件

| 文件 | 职责 |
|---|---|
| service/task_control.* | Control_Task：等TIM7→输入解释→云台→实际姿态→底盘命令→电机提交→遥测→整机收发 |
| service/operator_command.* | DBUS解释为统一操作指令；长度1队列发布 |
| service/chassis_command.* | 平移坐标转换、跟随PD及最终底盘命令 |
| service/gimbal_control.* | GM6020绑定、惯性Yaw双环、反馈与调参接口 |
| service/folding_arm.* | 两台DM4340的绑定、限位、MIT目标和500 Hz调度 |
| service/robot_kinematics.* | Yaw关节角、IMU航向、RobotState_t和私有姿态队列 |
| service/robot_link.* | 云台、底盘、小电脑的本端消息：0x100运动命令、0x300姿态、0x301自瞄目标、0x110..0x115裁判接收 |
| host/host_debug_exports.* | IMU、Yaw、底盘跟随及链路的变量目录与取样 |

```text
Control_Task每拍
  → OperatorCommand_Step：解释原始输入并发布统一操作指令
  → GimbalControl_Step：Yaw反馈与控制
  → RobotKinematics_Step：实际姿态与关节速度发布
  → ChassisCommand_Step：坐标转换、跟随PD、生成底盘命令
  → 重读输出许可，提交CAN1大疆电机组
  → FoldingArm_Step：更新两臂反馈，按500 Hz提交各自的CAN2帧
  → HostDebug_TelemetryStep：同拍取样
  → RobotLink_Send／RobotLink_Receive：周期末收发，接收结果供下一拍使用
```

航向目标由GimbalControl维护。板间报文保留末端仰角字段，机构几何和零位标定前该字段标记为无效。RobotLink_GetAutoAimTarget与RobotLink_GetRefereeData分别读取各自的最新值队列。

## 三轴绑定

| 轴 | 电机 | 总线 | 控制帧 | 反馈帧 |
|---|---|---|---|---|
| Yaw | GM6020 ID 1 | CAN1 | 0x1FF（组） | 0x205 |
| 大臂 | DM4340 软件槽位 0 | CAN2 | 0x081（MIT） | 0x391 |
| 小臂 | DM4340 软件槽位 1 | CAN2 | 0x082（MIT） | 0x392 |

两臂各自使用 `FoldingArm_Start`、`FoldingArm_SetPosition`、`FoldingArm_Stop` 和 `FoldingArm_GetState`。控制任务按轴调用，位置单位为电调坐标系的 rad。目标参考从使能后的实测位置开始，按配置的目标变化率推进。

装配前在电调配置 MIT、对应 ESC/MST ID 和 500 Hz 回传。每轴实测量程、机构行程、目标变化率和 MIT 参数集中在 `FOLDING_ARM_CONFIG`。离线默认参数留空，两臂因此无 CAN 发送。填写配置后，输出许可撤销、故障或反馈达到 100 ms 时清除本轴目标并提交失能帧。恢复需要更新的失能反馈和新的 Start。两臂的遥控映射等待机构参数确认。

## 常改入口

| 要改的内容 | 从这里开始 |
|---|---|
| Yaw绑定、方向、PID与限幅 | [gimbal_control.c](service/gimbal_control.c) |
| 大臂、小臂绑定、参数和发送频率 | [folding_arm.c](service/folding_arm.c) |
| 遥控按键、拨杆和摇杆映射 | [operator_command.c](service/operator_command.c) |
| 跟随PD、平移映射与底盘指令 | [chassis_command.c](service/chassis_command.c) |
| 实际Yaw关节角和姿态换算 | [robot_kinematics.c](service/robot_kinematics.c) |
| 板间报文或自瞄报文 | [robot_link.c](service/robot_link.c) |
| 上位机变量和可调参数入口 | [host_debug_exports.c](host/host_debug_exports.c) |
| 设备启用与任务创建 | [system_startup.c](system/system_startup.c) |

新增运动业务从 [task_control.c](service/task_control.c) 的每拍顺序接入，通过 [dji_motor.h](device/dji_motor/dji_motor.h) 或 [dm_motor.h](device/dm_motor/dm_motor.h) 调用设备。大疆协议、反馈或组帧改dji_motor.c，达妙改transport_dm_motor.c；总线硬件、DMA或中断问题再看Board与.ioc。

文件职责与调度见[架构与开发说明](../../../docs/README.md)，具体线格式见[通信协议](../../../docs/protocol/README.md)。编译/离线通过与最新镜像实机验收分别记录。

## 可用但未启用的设备

所有Device源码都已登记编译；增加业务时直接在本工程System初始化/创建所需任务，无需从种子迁移文件。当前运行任务保持原清单；VideoInput未启用，裁判UI未发送。安装方向/标定值在各自config_bmi088，不因公共实现同步而覆盖。Referee与VideoInput必须选择不同端口或择一启用，波特率先在.ioc配置并由CubeMX生成。

## DJI fixed-slot API

DJI Device uses dji_motor.c, dji_motor.h and dji_motor_config.h. Each Service initializes fixed CAN/M-or-GM/1..4 addresses, updates feedback and calculates through SetPidSpeed, SetPidPosition or SetEffort. task_control submits both buses once. Power participation is configured per motor; a 0 W board budget bypasses scaling. Submit optionally returns the current power result to its Service; only motor_test retains Deinit. See [the API contract](../../../docs/architecture/RM_F407_大疆电机库与调用契约_v0.1.md).
