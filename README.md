# DJI RoboMaster C板控制系统

**固件版本：2026.10.25 开发快照，云台／底盘精简版。**

基于RoboMaster C型开发板（STM32F407IGH6）的C语言固件，包含独立Bootloader、中性种子、云台和底盘工程，以及Python串口上位机。云台／底盘已完成基础上机运行验证；小电脑物理通信和整车全部工况尚未完整验收。A板代码为独立备用工程，不继承C板验证结果。

本仓库提供源码，需编译生成固件后下载。三个C板APP使用同一APP分区，一块板一次运行其中一个。

## 1. 工程与阅读入口

| 工程 | Keil项目 | 用途 |
|---|---|---|
| Bootloader | [RM_F407_Bootloader.uvprojx](firmware/bootloader/MDK-ARM/RM_F407_Bootloader.uvprojx) | 启动、串口升级与APP跳转 |
| 种子 | [RM_F407_Seed_App.uvprojx](firmware/app/MDK-ARM/RM_F407_Seed_App.uvprojx) | 新业务开发起点，默认不创建运动电机实例 |
| 云台 | [RM_F407_Infantry_Gimbal.uvprojx](firmware/infantry_gimbal/MDK-ARM/RM_F407_Infantry_Gimbal.uvprojx) | 两轴控制、底盘跟随及整机通信 |
| 底盘 | [RM_F407_Infantry_Chassis.uvprojx](firmware/infantry_chassis/MDK-ARM/RM_F407_Infantry_Chassis.uvprojx) | 四轮控制与组功率限制 |

```text
firmware/    C板四个独立工程：Core、Drivers、Middlewares、User和MDK-ARM
shared/      主机协议、编解码和Boot Request交接常量
host_tool/   Python串口上位机及C／A板适配
board_a/     A板独立备用工程
tools/       make_bin.cmd，构建时导出BIN
docs/        架构、任务、开发规范；protocol子目录说明通信格式
skills/      一份项目技术规范Skill
```

- 查看任务、控制链路或新增业务：[架构与开发说明](docs/README.md)。
- 查看上位机消息和整机CAN数据格式：[通信协议](docs/protocol/README.md)。
- 使用Python GUI／CLI：[上位机说明](host_tool/README.md)。
- 使用A板：[A板说明](board_a/README.md)。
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

四个C板工程独立构建，不能互相引用对方的User源码。Bootloader为裸机程序，不运行APP的FreeRTOS任务。详细文件职责和参数位置见[架构与开发说明](docs/README.md)。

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
    UART["UART DMA／IDLE中断"] --> RX["HostLink_RxTask：读字节、组帧、执行请求"]
    RX --> Reply["应答／RAM读写：调用公开接口"]
    Reply --> TX["UartTx_Task：独占UART发送"]
    TX -->|等待下一份数据| TX
    RX -->|等待新字节| RX
    DR["USART3接收通知"] --> DBUS["Dbus_Task：解码18B并发布输入"]
    DBUS --> DQ["遥控输入最新值队列"]
    DBUS -->|等待新字节| DBUS
    IRQ["gyro DRDY中断"] --> IMU["Bmi088_Task：SPI采集、Mahony、整帧发布"]
    IMU --> IQ["IMU／姿态最新值队列"]
    IMU -->|等待下一次DRDY| IMU
    CAN["CAN接收中断"] --> Raw["Board按总线＋ID覆盖原始最新帧"]
    Tick["TIM7每1ms通知"] --> Control["Control_Task：等待节拍，取得now和实测dt"]
    Control --> Feedback["GimbalControl_Step：读取遥控／IMU，更新两台电机反馈"]
    DQ -.-> Feedback
    IQ -.-> Feedback
    Raw -.-> Feedback
    Feedback --> Yaw["Yaw：航向目标 → IMU位置外环 → IMU角速度内环 → effort"]
    Yaw --> Pitch["Pitch：位置目标 → 编码器位置外环 → 速度内环 → 输出"]
    Pitch --> Kinematics["RobotKinematics_Step：发布实际姿态"]
    Kinematics --> Link["RobotLink_Step：底盘命令、姿态发送、目标接收"]
    Raw -.-> Link
    Link --> Submit["DjiMotor_SubmitCanGroups：提交CAN1／CAN2命令组"]
    Submit --> Samples["HostDebug_TelemetryStep：同拍取样并提交UART队列"]
    Samples --> End["EndPeriod记录耗时，回到等待节拍"]
    End --> Control
    Samples --> TX
    Submit --> CTX["CanTx_Task：独占CAN硬件发送"]
    Link --> CTX
    CTX -->|等待命令或邮箱通知| CTX
    Delay["每10ms到期"] --> Sys["System_Task：LED、按键；长按请求升级"]
    Sys -->|vTaskDelayUntil| Delay
```

云台一拍的实际顺序为：GimbalControl → RobotKinematics → RobotLink → 电机CAN组提交 → 遥测取样。图中Yaw、Pitch两条串级在同一控制拍依次计算，不是额外任务。Yaw两环使用IMU反馈，Pitch两环使用电机编码器反馈，不能互换。

底盘工程在同一个1kHz任务中执行ChassisControl：读取0x100命令 → 更新四轮反馈 → 车身速度分解 → 四轮速度环 → 组功率限制 → CAN2提交 → 遥测取样。种子只有控制节拍和遥测入口，未创建运动电机。种子的可选裁判任务及全部任务表见[任务与调度](docs/README.md#任务与调度)。

## 5. 上位机使用与恢复

上位机以Python源码运行，不提供EXE。按[上位机README](host_tool/README.md)安装依赖后运行`host_tool/run_gui.cmd`，或使用对应Python环境执行`host_tool/qt_gui.py`。

C板USART1为**TX PA9、RX PB7、921600、8N1、无流控**。USB-TTL采用3.3V逻辑，TX／RX交叉并共地，板子另行稳定供电。

1. 选择C板、有线串口和实际COM口，连接并探测。
2. OTA页选择正确APP BIN，确认Bootloader就绪后开始升级。
3. APP运行后加载板端变量目录，选择变量，开始或停止连续遥测。
4. 参数修改只写RAM；复位恢复源码默认值。需要固定参数时修改对应Service源码配置。

- APP无响应时，按住C板PA0用户键再复位／上电，保持至强制进入Bootloader；正常等待升级为黄灯慢闪。
- APP启动灯型结束后为绿灯心跳；心跳只说明系统维护任务在推进。
- 停止遥测不停止电机。升级前核对所选工程与机构状态，升级期间保持供电稳定。
- 串口只允许一个客户端占用。升级校验失败后可重新开始会话；CRC不提供身份认证或签名。
- 无线接口保留，但本仓库不含ESP32固件；有线串口可独立使用。

## 6. 第三方组件

firmware及board_a/firmware包含ST HAL、CMSIS和FreeRTOS，原始版权、许可证及声明保留在组件目录。上位机依赖pyserial、psutil、PySide6-Essentials、pyqtgraph和numpy，按requirements安装，依赖本身不打包进仓库。各组件继续适用其原有许可。
