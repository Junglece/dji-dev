# Generic Omni Infantry Chassis：User 代码地图

目标`RM_F407_Generic_Omni_Infantry_Chassis`，STM32F407 C板，APP地址0x08020000。与云台使用相同Bootloader布局，但各有独立镜像和User源码。

| 目录/文件 | 职责 |
|---|---|
| system/system_startup.* | 初始化对象，直接静态创建六个任务，含USART6裁判接收 |
| system/task_system.* | 10ms LED/按键/时间维护 |
| system/system_state.*、system_boot.* | 阶段/输出许可与OTA交接 |
| system/*timebase* | TIM2时间读取及TIM7通知/实测dt/时序诊断，不含业务循环 |
| service/task_control.* | Control_Task：接收命令→底盘计算→重读许可→CAN2完整组→同拍遥测→裁判转发→比赛UI |
| service/chassis_control.* | 四轮绑定/PID与几何默认值、命令年龄/使能、四轮逆解/缩放/方向映射及组功率；只读RobotLink命令副本 |
| service/robot_link.* | 读取/解码0x100运动命令与0x101显示状态，分别保存副本；控制拍末从裁判Device取副本，转发CAN1 0x110..0x115 |
| service/infantry_ui.* | 比赛画面、状态采集、几何/文字、显隐和34ms非阻塞发送；不新增任务 |
| device/referee/referee_link.* | USART6裁判常规链路21类解析与最新结果发布 |
| host/host_debug_exports.* | 46项目录，44只读、功率预算/开关2项可写，读取同一份底盘命令副本 |
| host | 正式上位机帧/请求、查询/调参/升级与遥测；不运行控制 |
| device | 完整DJI/达妙电机、BMI088、DBUS、裁判、图传输入、LED和按键；HAL-free公开接口 |
| board | 硬件映射、HAL、CAN按bus/ID保存原始帧、UART字节收发 |

六个自定义任务为CanTx、UartTx、HostRx、RefereeRx、Control、AppSystem；CubeMX另保留Spare。底盘没有DBUS、BMI088或小电脑接收任务，也不预建尚未使用的消息功能。

```text
CAN1 ISR → Board按bus/ID保存最新原始帧
TIM7 → Control_Task
  → RobotLink_Receive：分别读取/解码0x100运动及0x101显示状态
  → ChassisControl_Step：复制命令
  → 四轮反馈、逆解、轮速统一缩放、方向映射、速度PID、组功率
  → 重读输出许可 → CAN2 0x200完整组 → CanTx_Task
  → 同拍遥测 → UART TX → PC
  → RobotLink_Send → 裁判最新消息提交CAN1
  → InfantryUi_Step → RefereeGraphics → USART6 DMA → 比赛选手端
USART6 → Board字节流 → Referee_Task → 裁判结果队列
```

小电脑、云台和底盘是整机通信对端，属于Service业务；不作为device/board_link设备。命令解码不下沉Board。控制目标为转子rad/s，安装方向只映射目标，PID保持原始转子反馈符号。

电机初始化失败仍读取板间命令和响应主机，不在运行期重试。非法帧不刷新旧合法命令时间；link.rx_frames表示控制拍处理的新版本数，不是CAN硬件总收帧数。当前无合法命令或电机离线时输出为零。

## 常改入口

| 要改的内容 | 从这里开始 |
|---|---|
| 四轮型号、CAN口、ID、方向、PID与限幅 | [chassis_control.c](service/chassis_control.c) 顶部的四轮配置 |
| 底盘几何、速度与功率范围 | [chassis_control.h](service/chassis_control.h) |
| 板间运动、状态和裁判转发报文 | [robot_link.c](service/robot_link.c) |
| 比赛画面、坐标、文字和刷新节奏 | [infantry_ui.c](service/infantry_ui.c) |
| 上位机变量和可调参数入口 | [host_debug_exports.c](host/host_debug_exports.c) |
| 设备启用与任务创建 | [system_startup.c](system/system_startup.c) |

新增运动业务从 [task_control.c](service/task_control.c) 的每拍顺序接入，通过 [dji_motor.h](device/dji_motor/dji_motor.h) 或 [dm_motor.h](device/dm_motor/dm_motor.h) 调用设备。大疆协议、反馈或组帧改dji_motor.c，达妙改transport_dm_motor.c；总线硬件、DMA或中断问题再看Board与.ioc。

参数只改RAM，确认后写回源码；不保存NVM。接线与外设由Board/.ioc处理，Device/Service不引入HAL。

文件职责与调度见[架构与开发说明](../../../docs/README.md)，具体线格式见[通信协议](../../../docs/protocol/README.md)。编译/离线通过与最新镜像实机验收分别记录。

## 可用但未启用的设备

所有Device源码都已登记编译；增加业务时直接在本工程System初始化/创建所需任务，无需从种子迁移文件。当前运行任务保持原清单；VideoInput未启用；比赛UI已接入，本镜像实际选手端显示尚待验收。安装方向/标定值在各自config_bmi088，不因公共实现同步而覆盖。Referee与VideoInput必须选择不同端口或择一启用，波特率先在.ioc配置并由CubeMX生成。


## 比赛UI使用与现场验收

画面、坐标/颜色及状态处理只在service/infantry_ui.c/.h；UI_SEND_INTERVAL_MS=34，输入来自本地Referee结果和RobotLink_GetUiState。没有真实裁判身份时不发UI；身份来自步兵3/4/5或103/104/105，首次绘制需要按预算分多包完成。超电/摩擦轮动态值暂隐藏，图传B/C快捷键未接入。

现场按顺序检查：

1. 正确下载两端当前镜像，确认0x100运动和0x110..0x115裁判转发仍正常；云台0x101为100Hz，CAN1无新ID槽耗尽。
2. 裁判USART6为115200 8N1，身份与自身选手端一致；观察首绘、模式/热量/弹量/金币/倒计时更新。
3. 对照实际Yaw旋转方向与装甲显示；Pitch在330°/355°/10°分别为+25°/0°/-15°，图中抬头为正。
4. 断开云台显示链路只应隐藏相关动态项，运动/Host按各自协议工作；数据恢复后ADD，没有残留旧线或重复文字。
5. 对照真实客户端字体/字距、显示颜色和缺失图元，检查长时刷新、DMA忙/错误及身份切换；实测控制拍耗时和剩余栈，编译/预览不能替代这些结果。

## DJI fixed-slot API

DJI Device uses dji_motor.c, dji_motor.h and dji_motor_config.h. Each Service initializes fixed CAN/M-or-GM/1..4 addresses, updates feedback and calculates through SetPidSpeed, SetPidPosition or SetEffort. task_control submits both buses once. Power participation is configured per motor; a 0 W board budget bypasses scaling. Submit optionally returns the current power result to its Service; only motor_test retains Deinit. See [the API contract](../../../docs/architecture/RM_F407_大疆电机库与调用契约_v0.1.md).
