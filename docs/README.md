# 架构、运行与开发规范



## 工程边界



七个C板工程独立编译。种子为中性开发起点，不创建电机运动实例；Generic Omni Infantry 为通用全向轮步兵，含 [Gimbal](../firmware/generic_omni_infantry_gimbal/User/README.md) 和 [Chassis](../firmware/generic_omni_infantry_chassis/User/README.md)。Folding Omni Infantry 为折叠式项目，含独立云台与底盘；[电机测试APP](../firmware/motor_test/README.md)只使用CAN2，最多4台6020加4台3508/2006。六个APP均包含并编译完整Device：BMI088、DBUS、DJI电机、达妙MIT电机、裁判、图传输入、LED和按键；不用的设备不初始化、不绑定端口、不创建任务。Bootloader保持最小裸机。Bootloader不依赖FreeRTOS或APP业务。公共字节契约在shared，工程间不引用彼此User源文件。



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

- 所有任务在system/system_startup中直接静态创建，明确入口、优先级、栈和参数。种子默认8任务、云台7任务、底盘6任务、电机测试5任务；CubeMX另保留Spare。

- TIM2提供微秒时间；TIM7提供1kHz控制任务通知和实测dt。Service拥有控制循环，时基不反调业务函数。

- ISR只做硬件服务、时间／计数、固定槽复制与通知，不运行设备解码、PID或业务结果发布。



## CAN、UART、SPI与GPIO



整机消息ID统一定义于shared/protocol/robot_can_ids.h，当前编号和预留空间见[CAN分配表](architecture/RM_F407_CAN设备与ID表_v0.1.md#32-全局号段)。0x101以100Hz发送实际关节角、机械Pitch与操作模式；新增ID须同步核对物理网络冲突及Board槽容量。



Board CAN按bus＋标准ID保存最新帧：每路24条RX预分配静态队列，发送容量和装配地址见[CAN分配表](architecture/RM_F407_CAN设备与ID表_v0.1.md)。ISR覆盖原始帧，Device或Service按自身周期读取、解释。每路只有原始帧存储，不建立公共解析任务。一个CanTx任务独占硬件发送；提交成功不代表已经上总线。



UART是字节流。Board拥有DMA缓冲、恢复边界、唯一接收者通知和唯一主机发送FIFO；USART6另提供单帧DMA提交/完成状态，用于裁判交互，缓冲由Board持有到硬件完成。Host／DBUS／裁判各自解释协议；同一端口不可绑定两个消费者。种子使用USART1、USART3和可选USART6；底盘Board映射三路，实际任务使用USART1主机和USART6裁判；云台当前使用USART1／USART3，USART6映射已具备但不绑定接收任务。



SPI在Board完成取得锁、片选、传输、释放片选和锁的完整事务；Device规定寄存器、长度、dummy及单位换算。GPIO引脚和有效电平在Board，LED／按键设备只处理逻辑状态、灯型和事件。



## 设备与业务



DJI电机库统一为dji_motor.c、dji_motor.h和dji_motor_config.h。固定两路CAN、M/GM两组、每组1..4号；Init直接绑定槽位，无指针汇总和组注册。Service每拍UpdateFeedback后调用SetPidSpeed/SetPidPosition立即计算，最后统一Submit；功率参与由每台Config开关决定，0W旁路。完整语义见[大疆电机契约](architecture/RM_F407_大疆电机库与调用契约_v0.1.md)。



设备PID只处理自身编码器闭环。云台惯性航向和IMU角速度双环由gimbal_control组合，再以effort交电机；Pitch使用设备机械双环。几何、ID、减速比、方向、所选PID及限幅在各自控制配置，方向／减速比只在明确边界换算一次。



BMI088由一个gyro DRDY任务完成采集、Mahony、完整结果发布。安装方向与固定零偏在算法输入处理，原始芯片轴数据保留。DBUS负责18B解码、流组帧和完整结果交付；三个APP的裁判Device均具备21类常规下行消息解析，保留各消息自己的接收时间；详见[裁判接收协议](protocol/README.md)。USART6可配置常规裁判115200或图传921600，不能同时拥有两个RX消费者。VideoInput按A9 53/21B官方协议发布原始输入和按键次数，尚未创建任务或接入Service运动映射。裁判referee_graphics提供图元/文本/删除编码，底盘Service已接入比赛画面，内部34ms限频，最新镜像尚未实机验收。



裁判相关文件按职责命名：



| 位置 | 内容与调用边界 |

|---|---|

| device/referee/referee_link.c/.h | 收到UART字节后组帧、校验、解码并发布裁判结果；上行封装交互头/序号/CRC并提交Board。Referee_Task及Referee_*基础接口保持原名。 |

| device/referee/referee_graphics.c/.h | 接收通用图元/文字/删除参数，编码官方绘图内容并交给Referee_SendInteraction；公开入口为RefereeGraphics_Send/SendText/Delete。 |

| service/infantry_ui.c/.h | 底盘比赛画面：固定布局、真实裁判/云台状态、首绘/更新/显隐及34ms非阻塞调度；复用RefereeGraphics，无额外任务/注册器。 |

| board/board_uart.c/.h | 实际串口映射、DMA与发送事务完成，不识别裁判或UI内容。 |



图形命令的编码/提交是Device能力；这台机器人的画面内容和更新策略是Service业务。比赛UI不放入PC调试Host。Generic云台的发射机构由service/shooter_control.c/.h负责；其他APP不为它预建空模块。



小电脑、云台、底盘均为整机通信对端。云台robot_link集中0x100底盘命令、0x300姿态发送、0x301目标接收及0x110..0x115裁判接收；底盘robot_link接收并解码0x100运动命令、转发裁判信息；ChassisControl只读取解码后的命令副本。Board不解码业务，不把另一块控制板抽象成Device。自瞄目标是长度1队列的绝对角（byte6 bit1为视觉发射许可），GimbalControl_Step读取副本并在有效且未过期时接管两轴运动目标，过期退回遥控；ShooterControl按同一时效读该许可位决定拨盘，未收到或超时按小电脑离线放行；RobotLink本身不运行控制，也不发火。



RobotKinematics换算真实关节角、机械仰角及IMU航向，拥有私有姿态队列；RobotLink经公开GetOutput取副本。GimbalControl只保存两轴目标、PID历史和Yaw运行状态；操作模式归统一指令，底盘跟随参数与最终速度归ChassisCommand。底盘RobotLink只保留一份活动命令和原始接收时间，控制与Host各取副本；底盘运动诊断不再存放通信结果。



## 达妙4310/4340 Device

六个APP各自编译本工程 `User/device/dm_motor/dm_motor.h` 和 `transport_dm_motor.c`。公开头提供配置、完整请求、反馈和静态实例，C文件集中完成校验、编解码、Board收发与结果发布。Folding Omni Infantry Gimbal 的大臂和小臂使用达妙 MIT，由本工程 Service 按 500 Hz 调度。机构参数确认前两轴保持停用。

| API | 调用时机与职责 |
|---|---|
| `DmMotor_Init` | 调度器前校验并占用总线/装配位，创建长度1静态队列，初始失能 |
| `DmMotor_RequestFeedback` | 按总线和控制ID提交只读状态查询，可在失能时获取启动位置 |
| `DmMotor_UpdateFeedback` | 控制拍按总线和反馈ID读取DLC8，核对内嵌ID低四位，发布完整状态 |
| `DmMotor_GetState / GetRequest` | 复制最新值，保留原CAN时间戳。请求值为编码裁剪前的值 |
| `DmMotor_SetMit` | MIT五参数，`ESC_ID`，DLC 8 |
| `DmMotor_SetPosition` | 位置rad及正速度上限rad/s，`ESC_ID + 0x100`，两个小端float32，DLC 8 |
| `DmMotor_SetSpeed` | 有符号速度rad/s，`ESC_ID + 0x200`，小端float32，DLC 4 |
| `DmMotor_Disable` | 清除活动目标，下一次提交失能 |
| `DmMotor_Submit` | Service到提交时刻调用一次。许可与请求有效且反馈年龄小于100ms时，状态0提交FC、状态1提交目标。其余提交FD。返回1表示Board接纳 |

Service为每台电机分配静态实例，填入总线、1..8号装配位、固定模式及该电调读回的PMAX／VMAX／TMAX。使用[固定CAN号段](architecture/RM_F407_CAN设备与ID表_v0.1.md)配置实物ESC_ID、MST_ID及经典CAN波特率。运行中setter只更新对应模式的目标。当前按模式派生ID发送8字节FC/FD，原生模式的实物启停待验证。状态刷新和寄存器读取共用CAN ID 0x7FF，逐台查询并等待回帧；台架可用原始ESC_ID做只读查询。

运动开始前，Service可调用 `DmMotor_RequestFeedback`，再用 `DmMotor_UpdateFeedback` 和 `DmMotor_GetState` 取得带原始时间戳的位置，确认新鲜状态后锁存首个目标。正常控制拍顺序为更新反馈、读状态、发布目标、到提交时刻刷新当前时间与输出许可并调用Submit。重复读取旧帧不会续期。FC／FD由Board唯一发送任务处理，实际使能或失能以新鲜反馈为准。

达妙命令周期归Service，工程默认500 Hz（2 ms）。现有1 kHz控制拍可在本业务中按实际时间分频。初始化时令 `dm_phase_us` 为当前微秒时刻；控制拍更新反馈和目标后执行下面的提交段。丢拍后跳过已错过的窗口，每次调用只提交最新目标。

```c
const uint32_t dm_period_us = 2000u;
uint32_t now_us = SystemTimebase_NowUs();
uint32_t elapsed_us = now_us - dm_phase_us;
if (elapsed_us >= dm_period_us)
{
    dm_phase_us = now_us - elapsed_us % dm_period_us;
    (void)DmMotor_Submit(&motor, now_us, SystemState_OutputAllowed());
}
```

输出许可从允许变为禁止时，Service清除该轴的活动目标，并在检测到变化的控制拍调用一次 `DmMotor_Submit(&motor, now_us, 0)` 提交FD。与常规到期重合时只提交一次；后续按常规周期维持失能。FD请求电调退出使能，实际状态以新鲜回包为准。

**反馈过期与重新启动。** 轴已获得运动许可后，Service每拍在发布目标前用 `DmMotor_GetState` 检查反馈副本。无有效反馈，或 `(uint32_t)(now_us - state.rx_timestamp_us) >= DM_MOTOR_FEEDBACK_TIMEOUT_US`（100 ms），即清除本轴的运动许可和旧目标，调用 `DmMotor_Disable` 并在该拍提交一次FD。定时到期与保护触发重合时合为一次提交。随后仍按500 Hz提交FD以获得状态。回包恢复后，先看到新鲜状态0，再由新的启动指令授权并发布新目标；状态恢复或旧命令持续到达都不会自动启动。Device继续按反馈年龄和状态筛选启停与目标帧。

C板的100 ms是反馈判龄。电调的 `CAN Timeout` 监视电调收到命令的间隔，失去CAN链路时由电调本地处理。装机时逐台记录型号、固件和超时设定，核对该参数在实物上的断线保护行为。曾读回的 `TIMEOUT_RAW=0` 需要按具体固件确认含义。C板发送FD后，以新鲜状态0确认电调退出使能。

本工程4310/4340按命令触发状态回包规划。500 Hz是Service的命令发送节奏，每条命令成功往返时会得到一帧反馈。启动或只读诊断可用状态查询。1 kHz和250 Hz分别对应1000 us和4000 us；调整发送频率时改本业务的周期，按实装电机数和CAN负载验证。达妙Init参数为总线、装配位、固定控制模式和电调量程。其运行期接口只更新对应模式目标、获取反馈副本或请求失能。大疆Init还接收机械参考、限幅、PID及可选功率模型，运行期支持切换控制请求、修改增益、单台计算和按组提交；见[大疆公开调用顺序](architecture/RM_F407_大疆电机库与调用契约_v0.1.md#4-每拍调用和公开api)。

MIT在电调内计算位置刚度、速度阻尼和前馈项，典型关系为 `T = Kp*(p_des-p) + Kd*(v_des-v) + T_ff`。同一 `DmMotor_SetMit` 可表达位置控制、`Kp=0` 的速度控制和 `Kp=Kd=0` 的力矩前馈，均使用MIT协议。原生位置和速度闭环由电调执行。库保留电调反馈坐标和零点，位置、速度、力矩分别为rad、rad/s、N·m。反馈力矩来自电调估算。

MIT速度字段是闭环目标。目标位置变化率、实际超速阈值、机械行程与力矩约束由Service按机构定义。PMAX／VMAX／TMAX用于协议换算，Kp／Kd沿用现有MIT编码范围500／5。新装配按实测反馈核对方向、量程和停机行为。

编解码移植自 BNGU-BJ/dm-dev 提交 `c737370354fb733beb1bc3be3f4eed8507bf7237`，状态刷新可对照[达妙官方SDK](https://github.com/dmBots/motor-sdk/blob/main/Python%E4%BE%8B%E7%A8%8B/u2can/DM_CAN.py)。`tests/dm_motor_regression.py` 运行实际C实现，使用Board和队列替身验证编码、启停和反馈时效。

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

| Referee_Task，device/referee/referee_link.c | UART接收通知，解析裁判消息 | 4 | 512 | 可选／无／有 |

| System_Task，system/task_system.c | vTaskDelayUntil每10ms维护LED与按键 | 2 | 512 | 有／有／有 |



优先级为tskIDLE_PRIORITY的增量；F407每个StackType_t word为4字节。正常初始化下，种子默认启用裁判共8个自定义任务，云台7个、底盘6个；不包含CubeMX Spare、RTOS Idle和Timer任务。具体初始化条件和资源仍以各自system_startup.c为准。



同优先级任务不构成固定执行流水线。事件任务没有新数据时阻塞；唤醒仅表示可调度，不代表中断同步执行完整任务。控制任务优先级最高，读取已经发布的最新副本，不要求IMU与控制拍严格同相。若发生节拍积压，时基合并通知、记录漏拍并按实际dt计算，不连续补跑旧控制拍。



运行流程图见[首页](../README.md#4-实际运行流程图)。所有任务循环均由各自入口中的for (;;)维护，不在执行一次业务后退出。



## 控制拍的具体分工



| 工程 | task_control.c中的顺序 |

|---|---|

| 种子 | 等节拍 → 业务接入位置 → HostDebug_TelemetryStep → EndPeriod |

| 通用云台 | 等节拍 → OperatorCommand_Step → GimbalControl_Step → RobotKinematics_Step → ChassisCommand_Step → 电机组提交 → RobotLink_Send → RobotLink_Receive → EndPeriod |

| 底盘 | 等节拍 → RobotLink_Receive → ChassisControl_Step → CAN2电机组提交 → 遥测 → RobotLink_Send裁判转发 → InfantryUi_Step（非阻塞，内部34ms限频） → EndPeriod |



OperatorCommand_Step唯一负责将DBUS转换为操作意图；各业务Peek同一长度1队列。GimbalControl_Step读取统一指令，更新Yaw／Pitch反馈，再运行两轴闭环，不再解释原始通道或计算底盘跟随。Yaw：摇杆速度积分得到航向目标，IMU航向外环输出角速度目标，IMU角速度内环输出归一化effort，DjiMotor_SetEffort立即生成单电机输出。Yaw不再运行电机编码器速度PID。Pitch：摇杆调整并限制单圈位置目标，DjiMotor_SetPidPosition写目标并立即计算，设备位置环输出速度目标，再由设备速度环计算输出。



RobotLink_Receive在底盘每拍开始解码0x100，保留最后合法帧和原时间。ChassisControl_Step读取其命令副本，更新四轮反馈，将Vx／Vy／Wz换算为四轮转子速度并统一限幅，逐台SetPidSpeed立即计算。提交时机留在task_control，底盘Service的ChassisControl_Submit调用Device先做功率缩放和组帧，再将返回的本拍功率信息保存到诊断结构。



RobotKinematics换算实际姿态和关节速度；ChassisCommand读取统一指令与实际状态，完成平移旋转和底盘跟随PD。RobotLink_Send只编码已有结果，RobotLink_Receive只读取Board原始帧并解码，云台二者位于控制拍末尾，接收结果供下一拍业务使用；底盘接收在运动计算之前，保持本拍命令本拍执行。HostDebug只采集公开结果，物理发送归Board任务。



## 参数、设备与实际修改入口



| 修改内容 | 具体入口 |

|---|---|

| 操作来源、通道映射、死区和模式解释 | 云台User/service/operator_command.c |

| 两轴目标与运动控制 | 云台User/service/gimbal_control.c |

| 底盘平移、跟随／小陀螺和跟随P／D | 云台User/service/chassis_command.c/.h |

| Yaw惯性两环数学 | 云台User/service/gimbal_control.c内部PID区 |

| 云台ID、安装、增益、目标与输出限幅 | 云台User/service/gimbal_control.c/.h |

| 底盘运动分解、四轮组合 | 底盘User/service/chassis_control.c |

| 底盘几何、速度、功率预算默认值 | 底盘User/service/chassis_control.c/.h |

| 小电脑／云台消息、目标发布 | 云台User/service/robot_link.c/.h |

| 实际姿态与安装关系换算 | 云台User/service/robot_kinematics.c/.h |

| DJI协议、反馈、PID、功率与组帧 | User/device/dji_motor/dji_motor.c；仅包含公开dji_motor.h |

| 装机绑定与选用参数 | Service静态地址与DjiMotorConfig_t |

| 电机公共默认值和型号功率系数 | User/device/dji_motor/dji_motor_config.h |

| IMU采集、传输、姿态与固定校准参数 | User/device/bmi088的task、transport、attitude、config文件 |

| 调参目录与取样映射 | User/host/host_debug_exports.c |

| 任务创建、栈和优先级 | User/system/system_startup.c |

| 引脚、外设、HAL、DMA与片选 | User/board和对应.ioc |

| Flash分区、启动与Boot Request | 链接脚本、shared及APP／Bootloader交接代码 |



以上User路径相对于各自工程；Device能力完整保留，实际启用情况见system_startup。默认值和活动RAM由所属业务或设备保存，Host只通过公开setter修改；不在上位机、Host和Service分别复制一份活动参数。



## 新增功能的方式



从种子复制独立工程，在Service新建业务文件，初始化并调用所需Device公开接口，在task_control中显式列出每拍顺序。已有1kHz周期能完成的计算直接加入该拍，不为文件划分额外创建任务。需要独立周期或阻塞所有权时，再由system_startup集中分配任务资源和创建任务；循环仍留在实际模块。



业务新增不应迫使Board改变；只有引脚、外设资源或硬件事务变化时修改Board和.ioc。设备协议或处理能力变化时修改对应Device。公共实现同步到其他独立工程时逐项核对，不覆盖各自电机ID、实车PID、安装方向和端点配置。



## 代码修改规则



### 修改前与文件组织



先阅读根README、本文及受影响模块头文件。确认输入、输出、单位、所有者、调用时机和需要保持的行为。新增业务在Service中组合设备公开接口；只在硬件或设备能力实际变化时修改底层。



同一件事集中完成。文件按实际职责划分，不为层级创建转发壳，不把无关内容合成单体。文件名采用主体＋职责，如gimbal_control、chassis_control、robot_kinematics、robot_link；具体轴参数保留YAW／PITCH。



Service以完整业务为文件粒度：同一业务专用参数、状态和算法放入同一对C/H，按参数→私有状态→内部计算→公开接口组织；不为专用PID或少量配置单独开文件。操作解释、机构控制、姿态和板间通信保留独立业务边界。



配置、输入、历史和结果按意义分组；活动值唯一保存。不为未来可能的需求预建空算法、注册器、额外任务或函数指针框架。算法有实际复用需求时再拆分；纯数学接收显式状态／参数，不依赖HAL或设备全局变量。



自有代码使用C，统一缩进4空格、Allman大括号。每个函数写简明用途注释，必要时说明单位、调用上下文、阻塞和寿命；不写聊天经过或历史迁移叙事。保持上游版权、许可证和CubeMX USER CODE标记。



修改生成配置先改.ioc再由CubeMX生成，不手改生成器输出替代配置。移植公共修复时逐项同步使用该实现的副本，保留各工程实车PID、安装、端点和参数；不整目录覆盖。



### 变更与验证



重命名／职责整理保持参数、符号、单位、限幅、计算次序、周期及线上字节语义；算法行为修改独立说明。保留真实并发和硬件事务边界，删除实际冗余，不以压缩排版衡量精简。



每次只编译和验证受影响部分。固件确认0错误／处理警告、正确BIN导出及Map边界；主机确认启动、端口、板端目录、读写权限和OTA流程。硬件运行记录与编译结果分开，未测试项目明确标注。







## 文档维护与新会话接手



- 修改前先读根AGENTS.md、项目Skill及[重构准则](development/Device与架构重构准则.md)；代码/注释写法见[代码规范](development/coding_conventions.md)，源码交付见[发布检查](development/公开发布检查.md)。再按本次模块读取公开H、实现和实际调用点，不用重读全部历史聊天。

- 根README说明使用、总体架构、启动/下载与运行流程；本文索引职责和开发方式；protocol/README统一线上格式。每个主题只保留一个现行说明，其他入口引用；目录优先一个README，确有独立主题才保留专题契约，不按每轮对话新建报告。

- 现行文档直接描述当前代码，过时表述就地替换，不堆积“以前/后来”的迁移故事。决策原因、失败、原始试验和私有交接留在独立记录区，历史不回写。源码发布文档不引用本机绝对路径或私有记录。

- 交接先核对实际工作树、对应镜像和验证记录，区分已实施、离线通过、上机通过及延期。历史计划不是当前待执行指令，交接本身不授权烧录、动作或发布。仅文档交接不重复编译未改动固件。

- 发布副本必须带齐Skill引用的规范，Markdown相对链接随交付核对；源码检查、离线夹具与真实硬件验收分别报告。文档整理不自动增加功能、任务或保护框架。



## 仓库文件约定



源码、生成源码、ioc、Keil项目、链接脚本和必要构建命令随工程保存。编译输出、日志／CSV、参数实验、连接配置、调试器状态和个人路径保留本机，不提交。VS Code只纳入通用代码提示／任务／扩展建议；.uvoptx和.uvguix为本机调试状态。忽略规则不会自动移除已跟踪文件。



提交说明客观描述问题、最终变更、验证结果和限制，不写聊天经过或个人信息。第三方版权与许可保留在原组件；不为整理文档改写第三方声明。源码通信格式见[协议说明](protocol/README.md)，构建和下载步骤见[首页](../README.md)。



## 云台Service的最小业务边界



| 模块 | 唯一职责 |

|---|---|

| operator_command | 输入解释与统一操作指令发布；当前只接DBUS，不预建其他输入适配 |

| gimbal_control | 两轴控制及惯性PID；保留已有实车参数 |

| robot_kinematics | 根据设备反馈、安装零位得到实际角度与关节速度 |

| chassis_command | 从操作指令与实际姿态得到最终底盘速度，独立保存跟随P／D |

| robot_link | 整机CAN消息的发送编码与接收解码，不执行运动决策 |

| task_control | 现有1kHz循环中显式调用上述API，不创建额外业务任务 |



裁判接收与底盘到云台的转发已接入。Generic云台的发射机构已接入操作意图与反馈门；图传输入和视觉开火许可尚未实现，不为它们预建空模块。后续发射业务综合操作请求、机构状态和裁判条件；业务模式切换的新增响应策略另行设计，本轮保持既有启停和目标处理。



同拍结果直接通过结构体副本提供；操作、实际姿态、对端目标保留各自已有语义的发布队列，不建立通用消息总线或全局共享上下文。参数就近放置，不为每项功能额外拆配置层。Service不重复底层硬件检查，不添加自动恢复或额外异常管理。



硬件专项测试使用独立工程和启动入口。正式APP的OperatorCommand接入DBUS。
