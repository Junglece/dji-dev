# 架构、运行与开发规范

## 工程边界

四个C板工程独立编译。种子为中性开发起点，不创建电机运动实例；云台、底盘各有实车绑定和参数。Bootloader不依赖FreeRTOS或APP业务。公共字节契约在shared，工程间不引用彼此User源文件。备用A板工程保持自身芯片、链接边界及协议，不与C板混用。

## 目录与职责

| 目录 | 责任 |
|---|---|
| system | 对象初始化、全部静态任务的创建资源、阶段／输出许可、升级交接、系统时基及维护 |
| service | 机器人业务循环、运动组合、模式、机构参数及整机板间消息 |
| host | 上位机接收／组帧／请求／应答、调试目录、参数访问和遥测 |
| device | 具体设备的协议、算法及完整结果交付，不含HAL、引脚和具体外设句柄 |
| board | 硬件映射、HAL、GPIO/SPI事务、UART字节流、CAN原始帧、中断与必要的唯一发送任务 |

Board接口采用普通C函数。System决定何时维护／复位，Board实现硬件动作；任务创建归system_startup，循环归实际业务所有者。Service、Host、Device可使用FreeRTOS，但不能因此接触HAL。生成的Core／Drivers／Middlewares只保留生成器职责，自有逻辑位于User。

## 数据、任务和时间

- 最新完整结果采用长度1官方静态FreeRTOS队列，生产者Overwrite，消费者Peek副本。Get不暴露可写存储，读取不刷新来源时间。
- 唤醒一个固定任务使用任务通知；必须逐项处理的字节／事务采用有界FIFO；模块内部中间值采用局部或私有状态。
- 不维护自定义Blackboard、通用主题注册、动态订阅或任务工厂。
- 所有任务在system/system_startup中直接静态创建，明确入口、优先级、栈和参数。种子默认8任务、云台7任务、底盘5任务；CubeMX另保留Spare。
- TIM2提供微秒时间；TIM7提供1kHz控制任务通知和实测dt。Service拥有控制循环，时基不反调业务函数。
- ISR只做硬件服务、时间／计数、固定槽复制与通知，不运行设备解码、PID或业务结果发布。

## CAN、UART、SPI与GPIO

Board CAN按bus＋标准ID保存最新帧：每路16条RX、4条TX预分配静态队列。ISR覆盖原始帧，Device或Service按自身周期读取、解释。每路只有原始帧存储，不建立公共解析任务。一个CanTx任务独占硬件发送；提交成功不代表已经上总线。

UART是字节流。Board拥有DMA缓冲、恢复边界、唯一接收者通知和唯一主机发送FIFO。Host／DBUS／裁判各自解释协议；同一端口不可绑定两个消费者。种子使用USART1、USART3和可选USART6，派生C板工程当前使用前两路。

SPI在Board完成取得锁、片选、传输、释放片选和锁的完整事务；Device规定寄存器、长度、dummy及单位换算。GPIO引脚和有效电平在Board，LED／按键设备只处理逻辑状态、灯型和事件。

## 设备与业务

DJI电机库为十文件实现：transport拥有型号协议、读取／解码／换算／多圈／发布和CAN组帧；control拥有实例、请求、逐台计算及读取；control_pid拥有纯数学与参数类型；power拥有模型、组缩放及结果发布；validate拥有候选校验。初始化、设目标、逐台计算、可选组功率、完整组提交由控制拍明确安排，不提供StepAll或每电机任务。

设备PID只处理自身编码器闭环。云台惯性航向和IMU角速度双环由gimbal_control／gimbal_pid组合，再以effort交电机；Pitch使用设备机械双环。几何、ID、减速比、方向、所选PID及限幅在各自控制配置，方向／减速比只在明确边界换算一次。

BMI088由一个gyro DRDY任务完成采集、Mahony、完整结果发布。安装方向与固定零偏在算法输入处理，原始芯片轴数据保留。DBUS负责18B解码、流组帧和完整结果交付；裁判Device保留各消息自己的接收时间。USART6可配置常规裁判115200或其他用途，不能同时拥有两个RX消费者。

小电脑、云台、底盘均为整机通信对端。云台robot_link集中0x100底盘命令、0x300姿态发送和0x301目标接收；底盘ChassisControl直接读取并解码自身命令。Board不解码业务，不把另一块控制板抽象成Device。目标结果只入队列，不自动取得电机控制权。

RobotKinematics换算真实关节角、机械仰角及IMU航向，拥有私有姿态队列；RobotLink经公开GetOutput取副本。GimbalControl只保存一份航向目标，运行由mode推导；不重复保存armed／running。底盘只保留一份活动命令和原始接收时间。

## 参数和主机边界

源码默认值、活动RAM与历史各有唯一所有者。Host导出稳定ID、类型、单位、权限、默认值、范围及owner setter；PC枚举板端目录，不维护另一份逐变量表。Host不另存业务PID或直接写设备私有成员。

阶段为STARTING／ACTIVE／MAINTENANCE，输出许可由ACTIVE推导。控制计算及CAN组提交分别读取许可；Device仅接收布尔参数，不读取系统策略。Host参数只管理残帧超时和发送等待两项通信RAM值。设备端不实现参数持久化或隐藏Flash写入。

保留有限值／协议／机构限位／离线零输出／OTA维护约束；不增加无消费者的状态、重复缓存、任意恢复门、主机续期或自动初始化重试。Ki=0不产生积分，不引入隐藏饱和回算。


## 任务与调度

三个APP的任务分别在各自User/system/system_startup.c中创建。main先完成时基和私有对象初始化，调用SystemStartup_InitAndCreateTasks，再运行MX_FREERTOS_Init和osKernelStart。创建任务不会立刻执行其循环；调度器启动后，入口中的运行期初始化才开始。

| 任务入口／文件 | 触发与工作 | 优先级增量 | 栈word | 种子／云台／底盘 |
|---|---|---:|---:|---|
| Control_Task，service/task_control.c | TIM7每1ms通知，运行本工程控制拍 | 6 | 1024 | 有／有／有 |
| HostLink_RxTask，host/host_link.c | UART数据通知，组帧、请求处理 | 5 | 512 | 有／有／有 |
| Dbus_Task，device/dbus/dbus.c | USART3数据通知，解析并发布遥控输入 | 5 | 384 | 有／有／无 |
| Bmi088_Task，device/bmi088/task_bmi088.c | gyro DRDY通知，采集、融合、发布 | 5 | 768 | 有／有／无 |
| CanTx_Task，board/board_can.c | 命令提交／邮箱通知，发送最新待发帧 | 4 | 512 | 有／有／有 |
| UartTx_Task，board/board_uart.c | 等待发送队列，唯一主机UART发送者 | 4 | 512 | 有／有／有 |
| Referee_Task，device/referee/referee.c | UART接收通知，解析裁判消息 | 4 | 512 | 可选／无／无 |
| System_Task，system/task_system.c | vTaskDelayUntil每10ms维护LED与按键 | 2 | 512 | 有／有／有 |

优先级为tskIDLE_PRIORITY的增量；F407每个StackType_t word为4字节。正常初始化下，种子默认启用裁判共8个自定义任务，云台7个、底盘5个；不包含CubeMX Spare、RTOS Idle和Timer任务。具体初始化条件和资源仍以各自system_startup.c为准。

同优先级任务不构成固定执行流水线。事件任务没有新数据时阻塞；唤醒仅表示可调度，不代表中断同步执行完整任务。控制任务优先级最高，读取已经发布的最新副本，不要求IMU与控制拍严格同相。若发生节拍积压，时基合并通知、记录漏拍并按实际dt计算，不连续补跑旧控制拍。

运行流程图见[首页](../README.md#4-实际运行流程图)。所有任务循环均由各自入口中的for (;;)维护，不在执行一次业务后退出。

## 控制拍的具体分工

| 工程 | task_control.c中的顺序 |
|---|---|
| 种子 | 等节拍 → 业务接入位置 → HostDebug_TelemetryStep → EndPeriod |
| 云台 | 等节拍 → GimbalControl_Step → RobotKinematics_Step → RobotLink_Step → CAN1／CAN2电机组提交 → 遥测 → EndPeriod |
| 底盘 | 等节拍 → ChassisControl_Step → CAN2电机组提交 → 遥测 → EndPeriod |

GimbalControl_Step先更新Yaw／Pitch反馈，再运行Yaw惯性双环和Pitch编码器双环。Yaw：摇杆速度积分得到航向目标，IMU航向外环输出角速度目标，IMU角速度内环输出归一化effort，DjiMotor_ControlStep执行单电机输出处理。Yaw不再运行电机编码器速度PID。Pitch：摇杆调整并限制单圈位置目标，DjiMotor_SetPosition提交请求，设备位置环输出速度目标，再由设备速度环计算输出。

ChassisControl_Step解释本端0x100命令，更新四轮反馈，将Vx／Vy／Wz换算为四轮转子速度并统一限幅，逐台SetSpeed和ControlStep，最后执行全组功率缩放。CAN组提交留在task_control，功率限制后的输出才进入发送命令。

RobotKinematics只换算并发布实际姿态。RobotLink读取公开结果，处理小电脑／底盘消息；接收目标只发布目标信息，不自动改变运动控制权。HostDebug在同一控制拍取样后提交发送队列，串口物理发送由UartTx任务处理。

## 参数、设备与实际修改入口

| 修改内容 | 具体入口 |
|---|---|
| 云台模式、摇杆映射、两轴运动组合 | 云台User/service/gimbal_control.c |
| Yaw惯性两环数学 | 云台User/service/gimbal_pid.c/.h |
| 云台ID、安装、增益、目标与输出限幅 | 云台User/service/gimbal_control_config.c/.h |
| 底盘运动分解、四轮组合 | 底盘User/service/chassis_control.c |
| 底盘几何、速度、功率预算默认值 | 底盘User/service/chassis_control_config.c/.h |
| 小电脑／云台消息、目标发布 | 云台User/service/robot_link.c/.h |
| 实际姿态与安装关系换算 | 云台User/service/robot_kinematics.c/.h |
| DJI型号协议和完整反馈处理 | User/device/dji_motor/transport_dji_motor.c/.h |
| 电机实例、请求、逐台控制 | User/device/dji_motor/control_dji_motor.c与dji_motor.h |
| 电机内部PID、功率模型、候选校验 | 同目录control_pid、power_dji_motor、validate_dji_motor |
| IMU采集、传输、姿态与固定校准参数 | User/device/bmi088的task、transport、attitude、config文件 |
| 调参目录与取样映射 | User/host/host_debug_exports.c |
| 任务创建、栈和优先级 | User/system/system_startup.c |
| 引脚、外设、HAL、DMA与片选 | User/board和对应.ioc |
| Flash分区、启动与Boot Request | 链接脚本、shared及APP／Bootloader交接代码 |

以上User路径相对于各自工程，是否具备相应模块以该工程为准。默认值和活动RAM由所属业务或设备保存，Host只通过公开setter修改；不在上位机、Host和Service分别复制一份活动参数。

## 新增功能的方式

从种子复制独立工程，在Service新建业务文件，初始化并调用所需Device公开接口，在task_control中显式列出每拍顺序。已有1kHz周期能完成的计算直接加入该拍，不为文件划分额外创建任务。需要独立周期或阻塞所有权时，再由system_startup集中分配任务资源和创建任务；循环仍留在实际模块。

业务新增不应迫使Board改变；只有引脚、外设资源或硬件事务变化时修改Board和.ioc。设备协议或处理能力变化时修改对应Device。公共实现同步到其他独立工程时逐项核对，不覆盖各自电机ID、实车PID、安装方向和端点配置。

## 代码修改规则

### 修改前与文件组织

先阅读根README、本文及受影响模块头文件。确认输入、输出、单位、所有者、调用时机和需要保持的行为。新增业务在Service中组合设备公开接口；只在硬件或设备能力实际变化时修改底层。

同一件事集中完成。文件按实际职责划分，不为层级创建转发壳，不把无关内容合成单体。文件名采用主体＋职责，如gimbal_control、chassis_control、gimbal_control_config、robot_link；具体轴参数保留YAW／PITCH。

配置、输入、历史和结果按意义分组；活动值唯一保存。不为未来可能的需求预建空算法、注册器、额外任务或函数指针框架。算法有实际复用需求时再拆分；纯数学接收显式状态／参数，不依赖HAL或设备全局变量。

自有代码使用C，统一缩进4空格、Allman大括号。每个函数写简明用途注释，必要时说明单位、调用上下文、阻塞和寿命；不写聊天经过或历史迁移叙事。保持上游版权、许可证和CubeMX USER CODE标记。

修改生成配置先改.ioc再由CubeMX生成，不手改生成器输出替代配置。移植公共修复时逐项同步使用该实现的副本，保留各工程实车PID、安装、端点和参数；不整目录覆盖。

### 变更与验证

重命名／职责整理保持参数、符号、单位、限幅、计算次序、周期及线上字节语义；算法行为修改独立说明。保留真实并发和硬件事务边界，删除实际冗余，不以压缩排版衡量精简。

每次只编译和验证受影响部分。固件确认0错误／处理警告、正确BIN导出及Map边界；主机确认启动、端口、板端目录、读写权限和OTA流程。硬件运行记录与编译结果分开，未测试项目明确标注。A板是备用独立代码，不继承C板结果。


## 仓库文件约定

源码、生成源码、ioc、Keil项目、链接脚本和必要构建命令随工程保存。编译输出、日志／CSV、参数实验、连接配置、调试器状态和个人路径保留本机，不提交。VS Code只纳入通用代码提示／任务／扩展建议；.uvoptx和.uvguix为本机调试状态。忽略规则不会自动移除已跟踪文件。

提交说明客观描述问题、最终变更、验证结果和限制，不写聊天经过或个人信息。第三方版权与许可保留在原组件；不为整理文档改写第三方声明。源码通信格式见[协议说明](protocol/README.md)，构建和下载步骤见[首页](../README.md)。
