# DJI RoboMaster C板控制系统

**2026.12.06 开发快照**

基于RoboMaster C型开发板（STM32F407IGH6）的C语言固件，包含独立Bootloader、中性种子、云台、底盘和电机测试工程，以及Python串口上位机和电机测试网页。云台和底盘的基础控制已有上机记录。当前通用云台参数、CAN1 间歇失联、比赛 UI 和全车联调仍需实机验证。

本仓库提供源码，需编译生成固件后下载。六个C板APP使用同一APP分区，一块板一次运行其中一个。

## 本快照主要变更

- 固件拆分为七个独立 Keil 目标。通用和折叠步兵分别构建云台与底盘，电机测试通过独立 APP 和网页进行。
- DJI 电机驱动集中为固定槽位接口，按型号和驱动模式校验原始指令范围。GM6020 电压模式的满量程为 `±25000`。
- 底盘增加裁判数据转发和比赛 UI。达妙电机、图传输入和裁判接口由各 APP 按实际装配启用。

### 通用全向轮步兵云台

- **遥控和底盘联动**。遥控输入解释和底盘命令计算分别由独立模块负责。自由、跟随和小陀螺沿用原有档位语义，底盘命令由实际 Yaw 关节角完成坐标转换。
- **云台控制和调参**。Yaw 双环默认增益更新，位置环微分滤波时间可在 RAM 中调整。Pitch 增加可调重力前馈，源码默认关闭。两轴 GM6020 继续使用电压模式。
- **板间状态和裁判信息**。云台向底盘提供实际 Yaw 关节角、Pitch 角和操作模式，供比赛 UI 使用。同时接收底盘转发的裁判数据。
- **机构控制**。正式通用云台工程集成已有的发射机构控制模块及停机保护。
- **主机接口**。退役持续变量流、定时采集和采集到时停机，提供变量目录、单次读写、状态查询和 OTA。

模块入口见[通用云台代码地图](firmware/generic_omni_infantry_gimbal/User/README.md)，报文见[通信协议](docs/protocol/README.md)。

### 视觉联调

- **视觉与云台链路**。云台向视觉小电脑回传实际 Yaw 航向、Pitch 仰角和有效状态。当前固件接收绝对角度目标，并在目标失效或过期后恢复遥控。早期相对偏角台架与当前版本使用不同的目标语义。
- **台架验证**。PCAN-USB 已实测读到双轴姿态，并在停机状态下核对了 CAN1 角度回显、目标报文解析和失效状态。目标切换与超时回退已有离线回归覆盖。
- **整车验收**。实装相机和视觉小电脑的端到端跟踪、动态延迟及丢帧恢复仍待验收。

报文与坐标约定见[视觉与云台通信](docs/development/云台坐标与自瞄通信.md)。

## 1. 工程与阅读入口

| 工程 | Keil项目 | 用途 |
|---|---|---|
| Bootloader | [RM_F407_Bootloader.uvprojx](firmware/bootloader/MDK-ARM/RM_F407_Bootloader.uvprojx) | 启动、串口升级与APP跳转 |
| 种子 | [RM_F407_Seed_App.uvprojx](firmware/app/MDK-ARM/RM_F407_Seed_App.uvprojx) | 新业务开发起点，默认不创建运动电机实例 |
| Generic Omni Infantry Gimbal | [RM_F407_Generic_Omni_Infantry_Gimbal.uvprojx](firmware/generic_omni_infantry_gimbal/MDK-ARM/RM_F407_Generic_Omni_Infantry_Gimbal.uvprojx) | 两轴控制、底盘跟随及整机通信 |
| Generic Omni Infantry Chassis | [RM_F407_Generic_Omni_Infantry_Chassis.uvprojx](firmware/generic_omni_infantry_chassis/MDK-ARM/RM_F407_Generic_Omni_Infantry_Chassis.uvprojx) | 四全向轮控制与组功率限制 |
| Folding Omni Infantry Gimbal | [RM_F407_Folding_Omni_Infantry_Gimbal.uvprojx](firmware/folding_omni_infantry_gimbal/MDK-ARM/RM_F407_Folding_Omni_Infantry_Gimbal.uvprojx) | Yaw、两台达妙4340和独立位置接口 |
| Folding Omni Infantry Chassis | [RM_F407_Folding_Omni_Infantry_Chassis.uvprojx](firmware/folding_omni_infantry_chassis/MDK-ARM/RM_F407_Folding_Omni_Infantry_Chassis.uvprojx) | 沿用 Generic Omni Infantry Chassis 的底盘业务 |
| 电机测试 | [RM_F407_Motor_Test.uvprojx](firmware/motor_test/MDK-ARM/RM_F407_Motor_Test.uvprojx) | CAN2最多8台DJI电机、RAM调参和独立串口网页 |

```text
firmware/    C板七个独立工程：Core、Drivers、Middlewares、User和MDK-ARM
shared/      主机协议、编解码和Boot Request交接常量
host_tool/   Python串口上位机及C板适配
tools/       make_bin.cmd，构建时导出BIN
docs/        架构、任务、开发规范；protocol子目录说明通信格式
skills/      一份项目技术规范Skill
```

- 查看任务、控制链路或新增业务：[架构与开发说明](docs/README.md)。
- 查看上位机消息和整机CAN数据格式：[通信协议](docs/protocol/README.md)。
- 使用电机测试网页：[操作与专用协议](firmware/motor_test/README.md)、[HTML入口](firmware/motor_test/web/index.html)。
- 使用Python GUI／CLI：[上位机说明](host_tool/README.md)。
- 自动化修改入口：[AGENTS.md](AGENTS.md)及[项目Skill](skills/rm-f407-control-system/SKILL.md)。

## 2. 整体架构图

实线表示接口调用；System的虚线表示初始化和任务创建，FreeRTOS的虚线表示调度与同步支撑。这是职责图，不表示任务执行先后。

```mermaid
flowchart TB
    Core["Core：main与CubeMX生成的初始化"] --> Sys["System：启动、时基、维护、升级交接"]
    Sys -.-> Svc["Service：云台／底盘业务及RobotLink"]
    Sys -.-> Host["Host：请求、调参、遥测"]
    Sys -.-> Dev["Device：电机、IMU、DBUS、裁判、LED／按键"]
    Svc --> Dev
    Host --> Svc
    Host --> Dev
    Host --> Sys
    Svc --> Board["Board：外设映射、硬件事务、收发与中断"]
    Dev --> Board
    Host --> Board
    Sys --> Board
    Board --> HAL["STM32 HAL与硬件资源"]
    RTOS["FreeRTOS：任务、队列、通知"] -.-> Svc
    RTOS -.-> Dev
    RTOS -.-> Host
    RTOS -.-> Board
```

Service组合业务，Device提供设备能力，Board封装具体硬件；System集中创建任务，各模块自己维护循环。Host通过公开接口读写参数，业务参数仍归原业务所有。上层不包含HAL、具体GPIO或UART／SPI句柄。

七个C板工程独立构建，不能互相引用对方的User源码。Bootloader为裸机程序，不运行APP的FreeRTOS任务。详细文件职责和参数位置见[架构与开发说明](docs/README.md)。

## 3. 启动与下载流程图

```mermaid
flowchart TD
    Blank["空板首次安装"] --> SWD["J-Link／SWD下载Bootloader HEX至0x08000000"]
    SWD --> Reset["上电或硬件复位"]
    Reset --> BL["Bootloader检查Boot Request、用户按键和APP向量"]
    BL --> Choice{"请求升级或APP向量无效？"}
    Choice -->|是| Wait["串口等待升级：黄灯慢闪"]
    Wait --> Load["上位机发送所选APP BIN，写入0x08020000"]
    Load --> Verify{"镜像CRC32及向量校验通过？"}
    Verify -->|否| Wait
    Verify -->|是| App["跳转APP：向量表、时钟、外设和系统初始化"]
    Choice -->|否| App
    App --> Create["SystemStartup_InitAndCreateTasks创建静态任务"]
    Create --> Kernel["MX_FREERTOS_Init后启动调度器"]
    Kernel --> Run["各任务运行，控制任务启动TIM7"]
    Run -->|上位机请求升级或用户键长按| Request["进入维护态，写Boot Request并复位"]
    Request --> Reset
```

**构建要求：** Keil MDK、ARM Compiler 5.06 update 6及STM32F4设备支持包。打开上表对应工程并Build，确认0错误；构建命令自动调用make_bin.cmd导出BIN。首次克隆只使用已有生成源码，无需重新运行CubeMX；修改外设配置才先改.ioc再生成。

输出位于各项目的`MDK-ARM/<Target>/`。HEX自带地址，用于SWD；BIN不带地址，用于APP升级。make_bin.cmd支持FROMELF_EXE／KEIL_ROOT环境变量及PATH，不要求固定安装路径。VS Code配置用于代码提示，实际编译以Keil项目为准。

### 首次烧录

1. J-Link接SWDIO、SWCLK、GND、VTref，建议接NRST；C板稳定独立供电。在Keil Debug选择J-LINK／J-TRACE Cortex和SWD，确认识别STM32F407。
2. 编译、下载Bootloader HEX，起始地址为`0x08000000`。空APP时复位后等待升级。
3. 编译所选APP，可用SWD下载其HEX，或在串口上位机中选择其BIN升级。APP起始地址为`0x08020000`。
4. SWD更新APP时选择Erase Sectors，保留Bootloader；全片擦除后需先重新下载Bootloader。下载后硬件复位，由Bootloader启动APP。

不能把APP BIN写到0x08000000，也不能把Bootloader BIN送进APP升级入口。当前没有从0x08000000独立启动的APP版本。

| C板区域 | 地址 |
|---|---|
| Bootloader，48KB | 0x08000000..0x0800BFFF |
| 保留不用，80KB | 0x0800C000..0x0801FFFF |
| APP，896KB | 0x08020000..0x080FFFFF |
| SRAM Boot Request，32B UNINIT | 0x2001FFE0..0x2001FFFF |

Boot Request区域在两个镜像中保持一致，不参与普通RW／ZI初始化。上电向量检查只排除明显无效入口，不代表每次启动都重算整镜像CRC；完整CRC32校验在升级结束时进行。

## 4. 实际运行流程图

下面以云台正常控制路径为主线，列出各任务的触发和数据去向。各分支在单核FreeRTOS下按优先级并发调度，不是所有任务按图从左到右各执行一次。循环箭头表示返回阻塞等待。

```mermaid
flowchart TB
    UART["UART DMA／IDLE中断"] --> RX["HostLink_RxTask：组帧、执行请求"]
    RX --> TX["UartTx_Task：独占UART发送"]
    RX -->|等待新字节| RX
    TX -->|等待下一份数据| TX
    DR["USART3接收通知"] --> DBUS["Dbus_Task：发布原始操作输入"]
    DBUS --> DQ["DBUS最新值队列"]
    DBUS -->|等待新字节| DBUS
    IRQ["gyro DRDY中断"] --> IMU["Bmi088_Task：采集、Mahony、发布"]
    IMU --> IQ["IMU／姿态最新值队列"]
    IMU -->|等待下一次DRDY| IMU
    CAN["CAN接收中断"] --> Raw["Board按总线＋ID保存原始最新帧"]
    Tick["TIM7每1ms通知"] --> Control["Control_Task：等待节拍，取得now和dt"]
    Control --> Op["OperatorCommand_Step：解释输入、发布统一操作指令"]
    DQ -.-> Op
    Op -.-> OQ["统一操作指令队列：各业务Peek副本"]
    Op --> Gimbal["GimbalControl_Step：更新两轴反馈并执行控制"]
    OQ -.-> Gimbal
    IQ -.-> Gimbal
    Raw -.-> Gimbal
    Gimbal --> Yaw["Yaw：航向外环 → IMU角速度内环 → effort"]
    Yaw --> Pitch["Pitch：位置外环 → 编码器速度内环 → 输出"]
    Pitch --> Pose["RobotKinematics_Step：发布实际角度与关节速度"]
    Pose --> Chassis["ChassisCommand_Step：坐标旋转、跟随PD、最终底盘命令"]
    OQ -.-> Chassis
    Chassis --> Submit["DjiMotor_Submit：提交本板电机命令"]
    Submit --> Send["RobotLink_Send：编码并提交整机消息"]
    Send --> Receive["RobotLink_Receive：解码并发布，下一拍业务使用"]
    Referee["底盘Referee_Task：USART6解析并发布裁判数据"] --> Relay["底盘RobotLink_Send：只转发新消息，CAN1 0x110..0x115"]
    Relay --> Raw
    Raw -.-> Receive
    Receive --> End["EndPeriod记录耗时，返回等待节拍"]
    End --> Control
    Submit -->|大疆电机报文| CTX["CanTx_Task：独占CAN硬件发送"]
    Send -->|底盘命令／姿态报文| CTX
    CTX -->|等待命令或邮箱通知| CTX
    Delay["每10ms到期"] --> Sys["System_Task：LED、按键"]
    Sys -->|vTaskDelayUntil| Delay
```

云台一拍的实际顺序为：操作输入解释 → 云台控制 → 实际姿态 → 底盘命令生成 → 本板电机提交 → 整机发送 → 整机接收。统一操作队列只有输入解释模块写入；RobotLink不读取遥控通道、不计算运动目标。图中Yaw、Pitch两条串级在同一控制拍依次计算，不是额外任务。Yaw两环使用IMU反馈，Pitch两环使用电机编码器反馈，不能互换。

底盘工程在同一个1kHz任务中依次执行RobotLink_Receive读取并解码0x100命令，再由ChassisControl复制命令 → 更新四轮反馈 → 车身速度分解 → 四轮速度环 → 组功率限制 → CAN2提交 → 遥测取样 → 裁判转发 → 非阻塞比赛UI。种子只有控制节拍和遥测入口，未创建运动电机。种子的可选裁判任务、底盘裁判任务及全部任务表见[任务与调度](docs/README.md#任务与调度)。

## 5. 上位机使用与恢复

上位机以Python源码运行，不提供EXE。按[上位机README](host_tool/README.md)安装依赖后运行`host_tool/run_gui.cmd`，或使用对应Python环境执行`host_tool/qt_gui.py`。

C板USART1为**TX PA9、RX PB7、921600、8N1、无流控**。USB-TTL采用3.3V逻辑，TX／RX交叉并共地，板子另行稳定供电。

1. 选择C板、有线串口和实际COM口，连接并探测。
2. OTA页选择正确APP BIN，确认Bootloader就绪后开始升级。
3. APP运行后可加载板端变量目录。通用云台支持单次查询和RAM调参。支持变量流的APP还可启动连续遥测。
4. 参数修改只写RAM；复位恢复源码默认值。需要固定参数时修改对应Service源码配置。

- APP无响应时，按住C板PA0用户键再复位／上电，保持至强制进入Bootloader；正常等待升级为黄灯慢闪。
- APP启动灯型结束后为绿灯心跳；心跳只说明系统维护任务在推进。
- 停止遥测不停止电机。升级前核对所选工程与机构状态，升级期间保持供电稳定。
- 串口只允许一个客户端占用。升级校验失败后可重新开始会话；CRC不提供身份认证或签名。
- 无线接口保留，但本仓库不含ESP32固件；有线串口可独立使用。

## 6. 第三方组件

firmware包含ST HAL、CMSIS和FreeRTOS，原始版权、许可证及声明保留在组件目录。上位机依赖pyserial、psutil、PySide6-Essentials、pyqtgraph和numpy，按requirements安装，依赖本身不打包进仓库。各组件继续适用其原有许可。
