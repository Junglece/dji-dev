# 种子APP使用与开发说明

本工程是STM32F407IGH6、RoboMaster C型开发板的中性开发起点。它验证通信、时基、设备和上位机接口，不执行云台、底盘或电机演示。

## 1. 它包含什么

- FreeRTOS静态任务、TIM2微秒时间和TIM7控制释放。
- USART1主机协议、查询、RAM通信参数、变量目录、连续遥测和进入Bootloader。
- 两路CAN原始最新帧存储与唯一发送任务、共享SPI事务。
- BMI088采集/六轴姿态、DBUS输入、大疆单电机库及可关闭的USART6裁判接收。
- 系统LED、按键和软件升级交接。

本工程不创建电机实例，不提交电机命令组或板间运动帧。大疆库编译登记不等于启动电机。
它不包含角色选择、NVM、参数Flash保存、在线校准、加热控制或通用事件总线。

种子大疆库集中在 [device/dji_motor](User/device/dji_motor)。`dji_motor.h` 是业务入口，`dji_motor.c` 持有固定槽位、更新反馈、计算和提交命令，`dji_motor_config.h` 保存反馈超时、整板默认功率上限和各型号的缺省功率模型。各工程独立维护，具体装机方向、减速比、零位和限幅放相应 Service 的装机配置。

### 大疆电机接入

- 每条 CAN 预留 M、GM 两组，各用电调实体 ID 1–4。M 组可混合 C610/C620，命令为 `0x200`。GM 组只用 GM6020，同一总线统一采用电压帧 `0x1FF` 或电流帧 `0x1FE`。两条总线可以独立选择驱动模式。
- 启动前按 `{bus, group, id}` 调用 `DjiMotor_Init`，再用 `DjiMotor_SetPid(addr, loop, kp, ki, kd)` 设置使用的环。种子自身不初始化任何槽。
- Service 每拍先更新所有已绑定轴的反馈，再调用 `SetPidSpeed`、`SetPidPosition` 或 `SetEffort` 计算。保持同一个目标时也每拍调用。最后调用一次 `DjiMotor_Submit`。撤销单轴控制用 `Stop`，整板输出禁止时提交参数传 0。
- 反馈到达间隔达到 100 ms 时，反馈入口清控制历史和待发值，保留目标和最近反馈。下一帧合法反馈自动恢复目标，先用零积分历史计算。多圈计数保留断线前的参考，断线期间的转动量未知。
- 对配置中开启 `power_limit_enabled` 的电机，提交前按全板一个功率预算统一缩放。`SetPowerLimit(0)` 关闭缩放。3508 默认沿用已有拟合。2006 和 6020 默认用同式零系数，入组后仍随全板比例缩放。正预算求不到可行比例时，参与的槽发零。

BMI088设备目录为8个C/H：bmi088.h公开结果、逻辑连接与启动入口，transport_负责寄存器/SI读取，attitude_纯算法，task_bmi088.c负责DRDY流水线/结果队列，config_保存实际参数。APP用静态const Bmi088Connection_t绑定gyro/accel逻辑端点；实际SPI/片选/20ms预算在board/board_spi.c，DRDY匹配在board/board_irq.c，设备不含HAL或实际引脚。CAN/UART完整收发已分别集中board_can.c/.h、board_uart.c/.h；公开接口无HAL类型，派生使用相同接口，但后续改动仍须明确同步。DBUS和裁判各一对C/H集中接收→解码→发布。详见[IMU契约](../../docs/architecture/RM_F407_IMU与姿态实施方案_v0.1.md)、[裁判契约](../../docs/architecture/RM_F407_裁判系统Device契约.md)。派生的裁判Device未接入，实际设备清单独立。

GPIO同样由Board桥接：board_gpio.c/.h保存实际引脚和有效电平，device/button与device/led各一对C/H完成消抖事件和灯型执行。System的task_system持有静态实例、绑定及实际配置，每10ms直接调用；启动双闪三组、2Hz心跳、30ms消抖和2000ms长按升级不变，无新增任务或队列。改维护灯型/按键事件含义只改system/task_system，换引脚只改Board。接口及静态灯型寿命见[任务链路](../../docs/development/任务启动与通知链路_现行.md)。

| 项目 | 入口 |
|---|---|
| CubeMX | RM_F407_Seed_App.ioc |
| Keil | MDK-ARM/RM_F407_Seed_App.uvprojx |
| Target | RM_F407_Seed_App |
| OTA镜像 | MDK-ARM/RM_F407_Seed_App/RM_F407_Seed_App.bin |
| 链接脚本 | linker/RM_F407_App.sct |
| 自定义代码 | User/ |

所有路径相对本目录。开发目录保留正常编译产物、Map和日志；它们不提交或混入公开源码副本，无需每次开发后删除。

## 2. 环境与首次编译

现有工程使用Keil MDK、ARM Compiler 5.06 update 6及STM32F4设备支持。CubeMX用于修改硬件配置，直接编译已有生成文件不要求重新生成。

1. 在Keil中打开上述uvprojx，确认选择正确Target和ARM Compiler 5。
2. 配置本机编译工具，不把绝对安装路径写进仓库。
3. After Build调用仓库tools/make_bin.cmd，从AXF提取ER_IROM1生成OTA BIN。
4. 工具查找优先级：FROMELF_EXE环境变量、KEIL_ROOT下的ARM/ARMCC/bin/fromelf.exe、PATH及标准安装目录。
5. Build后确认0错误，处理告警，并查看Map边界。BIN与HEX不是同一种输入。

可在本机终端临时配置环境，再从该终端启动Keil：

```powershell
$env:KEIL_ROOT = Read-Host '输入本机Keil_v5目录'
$uv4 = Join-Path $env:KEIL_ROOT 'UV4/UV4.exe'
if (-not (Test-Path -LiteralPath $uv4)) { throw 'Keil路径无效' }
& $uv4 -b 'firmware/app/MDK-ARM/RM_F407_Seed_App.uvprojx' -t RM_F407_Seed_App
```

命令从仓库根执行。Keil工具路径由使用者输入；无需修改源文件。
VS Code的仓库配置使用KEIL_ROOT环境变量提供编译器头文件路径；编辑器提示配置不决定Keil真实编译结果。

## 3. 内存与下载

| 区域 | 含首尾地址 | 用途 |
|---|---|---|
| Flash 48KB | 0x08000000..0x0800BFFF | 独立Bootloader |
| Flash 80KB | 0x0800C000..0x0801FFFF | 保留不用，不是NVM |
| Flash 896KB | 0x08020000..0x080FFFFF | 当前APP |
| SRAM末尾32B | 0x2001FFE0..0x2001FFFF | Boot Request，UNINIT |

首次使用空板，先按[Bootloader说明](../bootloader/README.md)下载Bootloader。之后把本APP的BIN交给支持本仓库协议的主机进行OTA。
调试器下载APP时仍须使用本工程链接地址和脚本，不能把APP移到Flash起点，也不能整片擦除后忘记恢复Bootloader。
不生成Bootloader+APP合并Factory镜像。种子、独立云台和独立底盘具有相同APP链接地址，一块板一次只运行其中一个。

## 4. 接线与基本验证

| 通信 | 当前配置 |
|---|---|
| USART1主机 | TX PA9、RX PB7，921600、8N1，无硬件流控 |
| USART3 DBUS | RX PC11，100000、8数据位+偶校验、1停止位；HAL配置为9B含校验 |
| USART6可选设备 | RX PG9、TX PG14，默认裁判115200 8N1；图传用途为921600 8N1，不同时绑定两个接收任务 |
| CAN1 | RX PD0、TX PD1，1Mbit/s |
| CAN2 | RX PB5、TX PB6，1Mbit/s |
| BMI088 | SPI1，两颗芯片不同CS，gyro DRDY PC5 |
| 用户按键 | PA0低有效 |
| 三色灯 | 红PH12、绿PH11、蓝PH10，高有效 |

电气连接按开发板和收发器要求核对，不能把CAN差分线直接接MCU GPIO。UART连接TX/RX交叉并共地。
ESP32是可选透明桥；Bootloader和APP看见的仍是同一USART1字节协议，桥IP不是板型身份。

上电后绿灯先双闪-停顿三组，再按250ms亮/250ms灭显示2Hz心跳。它只证明系统维护任务在运行，不证明所有外设正常。
PA0长按约2秒请求升级，短按没有业务功能。Bootloader黄慢闪表示等待升级；重新下载APP后恢复APP灯型。
启动红灯分组表示main中的阶段码：1=HAL阶段、2=时钟、3=外设/启动组合阶段，不等于某个PID参数错误。

## 5. 启动和任务运行链

```text
Bootloader → APP Reset_Handler → main
  → SystemBoot_InitVtor → HAL/Clock/CubeMX外设初始化
  → Board_SafeState_Apply → SystemTimebase_Init
  → SystemStartup_InitAndCreateTasks
      初始化私有队列/配置/目录/互斥；直接静态创建默认八个任务
  → MX_FREERTOS_Init仅创建Spare → osKernelStart
      各任务入口初始化运行期硬件，并进入各自循环
```

| 任务入口 | 优先级 | 栈words | 唤醒/循环职责 |
|---|---:|---:|---|
| Control_Task | 6 | 1024 | 入口启动TIM7；通知后Wait→TelemetryStep→EndPeriod，无运动调用 |
| HostLink_RxTask | 5 | 512 | USART1 DMA/IDLE通知；字节→帧→请求处理 |
| Dbus_Task | 5 | 384 | USART3数据通知；18B解码→完整输入发布 |
| Bmi088_Task | 5 | 768 | gyro DRDY；采集→Mahony→完整设备结果发布 |
| Referee_Task | 4 | 512 | USART6数据通知；CRC组帧→21类裁判解码→最新结果；可在system_startup关闭 |
| UartTx_Task | 4 | 512 | 字节FIFO；独占USART1实际发送 |
| CanTx_Task | 4 | 512 | 提交/完成/错误通知；启动两路CAN并发送最新队列 |
| System_Task | 2 | 512 | 每10ms维护LED、按键和时间扩展 |
| CubeMX SpareTask | 0 | 128 | 占位，无业务 |

F407每个word为4B。栈配置不等于实测余量；新增业务后须检查最小剩余栈和最大执行时间。
通知只唤醒任务，不携带完整样本。任务不会执行一次就结束，而是在自己的循环中阻塞等待下一轮。
CAN中断按bus/ID覆盖原始长度1队列，设备按自己的频率读取。种子DJI可重复解析同一帧，保持原接收时间。GetState、GetControl 和 GetOutput 分别复制反馈、活动请求与输出，字段见 `dji_motor.h`。

SPI/BMI088/DBUS/CAN/裁判对象失败只跳过相应功能，不新增失败记录或自动恢复体系。种子控制拍不依赖CAN对象成功。
必要主机状态、配置、RX/TX对象或收发任务失败仍沿用现有main启动失败路径；本工程不承诺HardFault或内核损坏时APP通信继续可用。

## 6. 文件职责与调用位置

| 文件/目录（User下） | 修改它的场景 |
|---|---|
| system/system_startup.* | 初始化新模块；列出确需新增任务的栈、TCB、入口、优先级和参数 |
| service/task_control.* | 决定每个TIM7拍调用哪些Step及其顺序 |
| system/task_system.* | 低频LED/按键等，不启动其他任务 |
| system/system_state.* | STARTING/ACTIVE/MAINTENANCE和输出布尔值 |
| system/system_boot.* | VTOR、停控和Boot Request复位交接 |
| host/host_debug_exports.* | 本APP允许观察和修改的变量清单 |
| host/host_requests.* | 新增实际主机业务消息的固定分派 |
| host/host_link.* | 主机接收循环，不放电机控制或设备解码 |
| board/board_can.*、board/board_uart.*、board/board_spi.* | 实际总线映射、硬件事务及必要的收发任务，不解码设备 |
| device/<name> | 设备绑定/驱动/私有算法/任务结果，不依赖APP阶段 |
| system/system_timebase_1mhz.*、system/service_timebase_1khz.* | TIM2时间和TIM7任务释放/时序诊断，不认识运动函数 |

同一周期直接依赖的步骤按顺序调用，不为每个算法建任务。设备目录止于设备名，文件前缀区分职责，不新增空Sensor/Actuator/service层。

## 7. 读取传感器与发布结果

```c
ImuOutput_t imu;
if (Bmi088_GetOutput(&imu))
{
    /* 已取得完整副本；是否足够新鲜由本消费者判断。 */
    uint32_t age_us = SystemTimebase_NowUs() - imu.timestamp_us;
    if (age_us < 10000u && (imu.attitude_flags & 1u))
    {
        /* 此处使用imu.euler_rad或quaternion_wxyz，不触发新的SPI读取。 */
    }
}
```

示例须包含device/bmi088/bmi088.h与system/system_timebase_1mhz.h。10ms是示例消费者的要求，不是通用安全阈值。
设备在任务中Overwrite一份完整结构体，多个消费者Peek各自副本；首次发布前Get失败，读取不会延长原时间。
种子IMU固定陀螺零偏为0、安装为单位阵。它不是已标定的云台安装；换板/安装时在config_bmi088中填写本机实测值。
原始gyro为rad/s、accel为含重力响应的比力m/s²，姿态为六轴相对姿态；没有磁力计，yaw不是磁北且会漂移。

裁判通过device/referee/referee_link.h的Referee_GetOutput复制结果；检查对应received_mask与消息自身timestamp_us后再用限额。它不自动设置电机功率或输出许可。USART6的SYSTEM_USART6_REFEREE_ENABLED开关在system/system_startup.h，默认1；改为0释放端口，再在本工程.ioc选择波特率并生成、绑定需要的Device任务。VideoInput解析器已包含，但未创建任务或接入操作指令；释放端口不等于启用图传。主机USART1不变。

## 8. 上位机、变量和RAM调参

上位机源码随交付仓库放在host_tool。主机须支持shared/protocol的帧、系统/OTA和0x48..0x4B变量协议。

1. 选择C板协议和实际串口，或发现ESP桥后连接。
2. PING确认设备响应；连接成功只证明端口/TCP打开，不证明APP已响应。
3. 加载板端变量目录，不复用另一镜像的索引。
4. 勾选不超过16路，按字节预算选择频率，开始/停止遥测。
5. 连续流直到显式STOP、OTA或复位；停止遥测不改变运动许可。

种子共有17项RO：三轴gyro、三轴accel、roll/pitch/yaw、温度、DBUS四通道、滚轮和左右拨杆。没有电机目标或PID写入口。
调参协议另有两项通信RAM参数0x41..0x43；它们不是运动参数列表。
派生APP要添加可调变量，在host_debug_exports中声明稳定ID、类型、单位、范围和owner setter。主机自动枚举，无需维护逐变量Python名单。
写值须由原所有者校验完整候选；成功只改RAM，复位恢复源码默认值。将满意结果人工写回源码后再编译。
遥测允许因带宽/队列压力丢样并计数；1kHz采样不意味着无线链路无缺口，PC渲染帧率也不是设备采样频率。

## 9. 从种子建立新应用

1. 复制firmware/app的完整工程源码/配置（User、Core、依赖、ioc、Keil、linker），而非仅复制User；不带构建输出、调试会话或临时目录，不从实车云台复制无关业务。原开发目录中的这些文件无需删除。
2. 重命名目录、ioc Project Name、uvprojx/uvoptx Target、输出目录和RTE/调试配置。
3. 保留APP链接起点、Boot Request和主机升级入口；使用自己工程的CubeMX配置。
4. 新建service/motion.c/.h，在这一对文件内分组保存业务参数、私有状态及控制流程，初始化自己的设备实例。
5. 在system_startup接初始化，在task_control明确调用Step；确需独立阻塞任务才增加静态创建项。
6. 给全部相关电机计算后，在一个位置提交本总线完整命令组；不要让两个模块同时控制同一实例。
7. 更新本APP导出表及Keil源登记，运行对应回归、编译和Map检查。

同名驱动副本不会自动同步。公共大疆/CAN/UART修复检查三个APP；BMI088等全部Device实现均检查三个APP；未启用不等于不包含源码。ID、安装、零偏、PID和几何保留各APP自己的值，不整目录覆盖。先运行python -B tools/compare_app_copies.py；只读差异分类、同步步骤与本地Git使用见[架构与开发说明](../../docs/README.md)。新目录还需检查shared相对路径；只有放在同一firmware层级的副本才能直接沿用现有相对关系。
详细示例见[APP开发入口](../../docs/development/APP控制模块开发入口.md)，规则见[代码规范](../../docs/development/coding_conventions.md)。

## 10. 离线与实物验收

从仓库根运行（Python 3，C回归需GCC；Windows可使用已有WSL GCC）：

```text
python -B tests/seed_app_regression.py
python -B tests/app_startup_regression.py --app app
python -B tests/task_control_regression.py --app app
python -B tests/host_link_regression.py --app app
python -B tests/seed_debug_stream_regression.py
python -B tests/bmi088_regression.py --app app
python -B tests/dji_motor_regression.py --app app
python -B tests/architecture_boundary_check.py --app app
pwsh -NoProfile -File tools/verify_p0.ps1 -App app
```

P0需要已编译的Map；不要把没有产物的检查记为PASS。快照在确认修改后生成，CubeMX前后Check，不能用Snapshot覆盖未经解释的生成差异。
实物另验启动/查询/OTA、传感器方向、数据年龄、CPU执行时间、栈余量和物理总线恢复；离线桩不证明这些项目。
发布前按[发布检查](../../docs/development/公开发布检查.md)检查单独准备的源码交付副本，保留许可证；不要清空开发目录的本地数据和构建缓存。
