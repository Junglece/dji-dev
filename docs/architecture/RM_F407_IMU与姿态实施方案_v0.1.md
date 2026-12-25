# RM F407 BMI088 设备与姿态契约

更新：2026-10-22。设备实现位于 `User/device/bmi088`，种子硬件桥接位于 `User/board`。
三个APP均包含相同职责的Board SPI与8文件设备布局；当前种子、云台由SystemStartup创建BMI088任务，底盘不启用。各自安装/补偿配置独立；编译/离线结果与实机采集、方向、时序验收分别记录。

## 1. 运行链

```text
main → SystemStartup_InitAndCreateTasks → BoardSpi_Init → Bmi088_InitOutput（长度1队列）
  → system_startup直接xTaskCreateStatic(Bmi088_Task, ..., &s_bmi088_connection, ...)
调度器启动 → Bmi088_Task → Mahony_Init → Bmi088Transport_Init(connection)
PC5 gyro DRDY → HAL EXTI → board/board_irq.c匹配引脚
   → Bmi088_GyroDrdyFromISR（最新时刻/计数/通知）
   → Bmi088_Task 阻塞结束
   → Bmi088_ProcessOnce
       → ReadGyro → ReadAccel → ReadTemperature
       → Mahony_Update → Quaternion_ToEuler
       → 沿用陀螺仪 DRDY 时间戳 → xQueueOverwrite（整份 ImuOutput_t）
   → 多个消费者 Bmi088_GetOutput → xQueuePeek（各自副本）
       ├─ HostLink 0x44 / 0x45
       ├─ host_debug_exports：控制拍的观测取值
       └─ 后续业务 / 外部多设备融合
```

只创建一个 BMI088 任务，优先级5，栈768个32位word。本设备寄存器只由这个任务访问；其他设备可经公共SPI事务接口共享SPI1。
gyro 配置 ±2000dps、1000Hz/116Hz；accel 配置 ±6g、1600Hz，但不再启用独立加计 DRDY。
加计与温度每个 gyro 工作轮次读取一次；读取频率不等于温度芯片内部更新率。

采集、融合和发布在同一轮中顺序执行。统一发布不是硬件同步采样承诺；
数据来自本轮读取到的各器件当前寄存器。温度也可能连续多轮相同。

## 2. 目录和函数

种子与云台均采用8个C/H文件，目录止于具体设备。安装与固定零偏归各自config_bmi088.c，不覆盖实测值。底盘没有BMI088。

```text
User/
├─ board/
│  ├─ board_spi.c/.h            逻辑端点映射、片选、锁和完整HAL传输
│  └─ board_irq.c               匹配实际DRDY引脚并通知设备
└─ device/bmi088/
   ├─ bmi088.h                  结果/诊断，以及分组的启动入口
   ├─ transport_bmi088.c/.h     使用逻辑端点，寄存器、初始化、SI读取与芯片诊断
   ├─ task_bmi088.c             等通知→读取→融合→完整发布；队列与消费者Get
   ├─ attitude_mahony.c/.h      安装/补偿输入与纯六轴数学
   └─ config_bmi088.c/.h        实际源码参数
```

| 修改目的 | 文件/函数 |
|---|---|
| 实际SPI、两片选、20ms预算 | board/board_spi.c的s_buses/s_devices |
| gyro/accel逻辑端点绑定 | system/system_startup.c的s_bmi088_connection，作为任务参数传入 |
| 芯片寄存器、量程、dummy、单位 | transport_bmi088.c的WriteRegister/ReadRegisters/InitGyro/InitAccel |
| 设备内采集 | Bmi088Transport_Init/ReadGyro/ReadAccel/ReadTemperature |
| 芯片诊断 | Bmi088Transport_GetDiagnostics |
| 实际中断匹配与通知 | board/board_irq.c的HAL_GPIO_EXTI_Callback → Bmi088_GyroDrdyFromISR |
| 任务正常流程 | task_bmi088.c的Bmi088_Task → Bmi088_ProcessOnce |
| 业务读取 | bmi088.h的Bmi088_GetOutput/GetDiagnostics |
| 纯数学 | Mahony_Init/Update、Quaternion_ToEuler；首次重力对齐为私有AlignFromGravity |

Board SPI拥有锁、CS低→传输→CS高及失败收尾；transport只保存System启动提供的逻辑端点并组织寄存器命令和长度，不包含HAL、main.h、物理引脚或SPI句柄。两芯片保留独立、显式的初始化步骤，第一颗失败也尝试第二颗，不用寄存器脚本或虚表。
芯片诊断只在transport保存；task只保存采集与发布计数。纯算法与实际参数保留独立，公开入口不再暴露寄存器读取函数。

种子任务私有诊断仅保存通知/合并/发布次数、dt/拒绝次数和最长执行时间。芯片ID、初始化结果与读取失败计数只归transport；Bmi088_GetDiagnostics在短临界区内组合完整公开副本，栈水位在查询时测量，不在任务启动时缓存第二份ID/结果。Device不保存恒零的hard_resets；Host编码时保持线上兼容槽为0。首次对齐标志为MAHONY_FLAG_INITIAL_ALIGNMENT，位值为4。采集和融合数学、输出结构及0x44/0x45布局不变。

BoardSpi_Init()由SystemStartup_InitAndCreateTasks创建静态互斥锁。BoardSpi_Transfer(device, tx, rx, length)接收BoardSpiDevice_e逻辑端点，完成取得锁→CS低→传输→CS高→释放锁。20ms总预算覆盖锁等待和HAL传输，失败也收尾；失败时rx内容不保证有效，设备读取成功后才复制输出。仅任务上下文调用，无独立SPI任务。每次长度由芯片驱动指定；gyro/accel的命令、dummy和寄存器格式不进入Board。

Bmi088Connection_t只含gyro/accel两个逻辑端点。APP静态const绑定须在任务生命周期内有效，Bmi088_Task借用此参数并由transport复制使用；不创建连接队列或动态注册。种子把BOARD_SPI_IMU_GYRO/ACCEL绑定到该设备，实际SPI1和两片选只在Board定义。换接线改Board和必要的CubeMX设置；换逻辑端点改System启动绑定；改量程/协议改transport；改安装/零偏改config_bmi088.c。

当前共享SPI1沿用CubeMX设置，接入的其他从设备必须兼容相同模式/时钟；不同模式的切换待实际设备需要时实现。尚无I2C外设，不预建空实现。公共CAN已按Bus+ID保存原始队列，Device主动读取；种子Board UART按逻辑编号分隔独立字节接收者，实际句柄为私有。具体规则见模块数据与所有权契约。
Mahony 不包含 HAL、FreeRTOS、设备全局变量或函数指针表，状态由调用者显式持有。
算法参数和安装矩阵来自设备源码配置，不从隐藏全局读取。

## 3. API 调用边界

- `Bmi088Transport_Init(connection)/ReadGyro/ReadAccel/ReadTemperature` 在设备任务中直接调用。
  失败返回0，不覆盖读取函数的调用者输出；外部消费者不直接访问本设备寄存器，使用GetOutput；其他设备使用公共SPI接口。
- `Bmi088_InitOutput`只准备结果队列；任务入口Bmi088_Task由system_startup直接静态创建并传入const Bmi088Connection_t，不在设备内部创建。
- `Bmi088_GyroDrdyFromISR` 只记录最新 DRDY 时间、次数，并通知已初始化任务。
- `Bmi088_GetOutput` 是应用/主机的正常读取入口。第一次完整发布前返回0，
  之后 Peek 同一个结果，不消耗队列项，不返回可写存储指针。
- `Bmi088_GetDiagnostics` 读取 ID、初始化结果、通知/合并/发布数、读取失败、实测dt、
  最大执行时间、最小剩余栈。诊断不是样本一致性组；线上hard_resets兼容槽由Host保持0。
- 不提供自动/手动校准、NVM、加热、自检或热切换接口。

应用示例：

```c
ImuOutput_t imu;
if (Bmi088_GetOutput(&imu))
{
    /* 消费者按自己的需要检查 timestamp_us，再使用欧拉角/四元数/原始量。 */
    use_attitude(imu.euler_rad, imu.quaternion_wxyz);
}
```

这里的 use_attitude 是调用示意，不是正式库 API。读取只是复制结果，不会运行一次SPI或算法。

## 4. 结果和时间语义

`ImuOutput_t` 包含：本轮陀螺仪 DRDY 时间、芯片轴角速度(rad/s)、芯片轴比力(m/s²)、
温度(°C)、WXYZ四元数(body→world)、ZYX欧拉角(roll/pitch/yaw，rad)、
gyro_body_rad_s[3]（融合使用的已扣零偏/安装变换角速度）、姿态flags。
reserved 清0。bit0有效、bit1加计降权、bit2首次重力对齐；运行中不触发硬重置。

原始测量不做零偏、比例或安装补偿。比力不是去除重力后的线加速度。
BMI088 测量角速度，不测角加速度，也没有磁力计。

timestamp_us 取本轮陀螺仪 DRDY 的中断时刻，数据年龄包含调度、读取和解算耗时。内部积分 dt 使用前后成功读取轮次的
gyro DRDY 时间差，以 uint32 无符号减法跨回绕。首轮用加计对齐，不虚构1ms积分。
合并通知只处理最新轮次，用实际间隔，不补跑无法恢复的寄存器历史。

一轮任一读失败不发布半帧；队列保留上一完整结果及原时间。释放SPI锁/片选后，失败轮次vTaskDelay(1u)阻塞一个RTOS tick，使低优先级任务有运行机会，再沿原DRDY通知循环继续。正常采集/融合不增加延时，不清通知、不重建设备或自动复位。首次初始化失败不发布结果。
非法后续dt（0或超过源码 max_dt_s）跳过该轮，计数并以当前DRDY重建下一间隔。
消费者决定旧结果是否仍能使用；设备不附加全车停机策略。
查询0x44/0x45可读取旧完整结果；调试Capture要求年龄小于10ms，否则valid=0。

## 5. 安装与固定零偏

每个APP各有config_bmi088.c。种子firmware/app的gyro_bias_rad_s为0、sensor_to_body为单位阵；新板实测后再配置，不继承另一块板的标定。独立云台firmware/infantry_gimbal保留芯片轴固定零偏(rad/s)：{+0.0005381691, +0.0001027854, -0.0004219633}，来自用户确认全程静止的telemetry_20261016_200508_62720900.csv，54929点、54.928秒均值。这是本板本次工况估计，不代表跨温度或换板通用值。当前底盘不含BMI088设备。
task_bmi088把该数组显式传给Mahony_Update；算法先扣陀螺零偏，再应用安装矩阵，不修改输入数组或公开原始测量。没有新增补偿字段、自动估计、滤波器或Flash保存。accel_bias_mps2[3]=0、accel_scale[3]=1仍为未启用的预留参数；不把静止重力当成加计零偏扣除。
Mahony将本轮实际使用的角速度保留在显式状态gyro_body_rad_s，设备任务复制到同一ImuOutput后一次发布。应用不重复扣零偏或从原始轴猜测反馈；原始gyro_sensor_rad_s仍单独保留，线协议0x44/0x45字段布局不变。
云台安装矩阵：参考X=芯片Z、参考Y=芯片Y、参考Z=-芯片X，即{{0,0,1},{0,1,0},{-1,0,0}}。矩阵正交且行列式+1，保持右手坐标；种子单位阵不宣称对应实车朝向。
用户静止/逆时针转动记录确认芯片X近似竖直、俯视逆时针gyro X为正。参考Z向下，因此该转动的yaw减小。用户仅需yaw并允许任选水平参考；参考X/Y不宣称对应真实车头/右侧，不是完整机械安装标定。后续需要整车坐标变换时再标定水平朝向。
原始gyro/accel输出不换轴；姿态由同一矩阵同时转换gyro/accel后计算，yaw为相对航向而非磁北。不能只反转速度而沿用不匹配的姿态角。

不在设备里采集零偏、等待静止、初始化校准状态机或写Flash。
上位机可继续记录未补偿原始数据，离线估计后由开发者更新现有源码常量。
艾伦方差/频谱属于离线分析，不进入设备实时流水线；本版不加低通或陷波。

Mahony 首次重力对齐是姿态初始化，不是校准。
六轴 yaw 没有绝对航向，会受零偏影响漂移。
运行中保留陀螺积分与渐进加计修正，不根据加计方向误差重建整个四元数。
Mahony配置不含未参与运算的运行期硬重置阈值。偏心旋转的向心/切向加速度不是重力，
现有模长降权不能完全排除其影响；取消硬重置只解决航向突跳，不保证动态绝对精度。

## 6. 外部融合扩展位置

未来另一个设备可独立发布其完整结果。
跨设备纯算法放 `User/algorithm/attitude_fusion`，取设备数据、调用算法和发布结果的业务组合放
`User/service/fusion`。当前没有消费者，不创建空目录、任务或通用融合框架。
外部融合可取本设备原始量，不必重新拆开本设备，也不把外部传感器耦合到Mahony。

## 7. 主机线格式

0x44仍为108B样本/24B诊断，0x45仍为52B姿态；具体偏移唯一真源是shared/protocol。
0x44的gyro/accel现在是芯片轴原始SI，两个时间字段均为本轮陀螺仪 DRDY 时间，未独立标记加速度计采样时刻；
各样本计数均为完整发布计数，加计独立DRDY/漏样为0。
旧校准/bias槽位为0，op=1明确返回ERR_PARAM，不假装执行校准。
op=2总耗时使用gyro_exec_us_max槽位，独立加计耗时与分位数槽位保留0。
0x45更新数为完整输出数，coalesced为gyro通知合并数，op=2不支持。

调试原始量使用新ID 0x0231..0x0233和0x0241..0x0243；
名称 imu.gyro_sensor_x/y/z、imu.accel_sensor_x/y/z。
种子和云台均含上述六项原始观测和只读imu.yaw（0x0263，deg），种子另含roll/pitch、温度与DBUS输入；完整目录见调试变量契约。姿态要求有效且结果年龄小于10ms；姿态无效不影响仍有效的原始量。不将旧机体轴ID改作原始芯片轴含义。PC重新加载本APP目录即可，无逐变量名单改动。
imu.yaw范围为[-180,180]附近，跨界按圆周角理解，不是连续多圈角；yaw.position为电机单圈编码器角，两者参考系不同。单次流最多16项。云台所有运行档位都使用融合yaw及gyro_body_rad_s[2]作惯性双环，两者同时乘YAW_IMU_DIRECTION=-1。编码器关节夹角只供底盘追随/平移坐标旋转，不切入yaw机械位置环。已有旋转CSV没有编码器通道，不声称完成实物电机反馈极性验证。pitch仍为机械双环；种子不执行这些控制。
旧固定脚本若按校准/双任务/机体轴判定，不能用来验收此接口。

## 8. 验收

- 新链路编译0错误/0警告，Map/生成区边界通过。
- 离线编译真实器件/算法/任务C：字节序、dummy、单位、温度符号、
  固定16次初始化事务及8个等待点、芯片ID不符和首事务失败不短路另一芯片、
  公共SPI锁覆盖片选、不同片选、失败收尾/预算回绕、未发布/失败保持、实测dt/回绕、安装方向、固定零偏扣除/真实转动保留/原始量不变、通知合并、多消费者读取。
  RTOS桩只验证调用逻辑，不替代真实调度和队列互斥证明。
- 无线OTA后检查两芯片ID、约1kHz完整发布、统一时间、有限温度、
  四元数模长、更新递增、栈、最大执行时间和控制漏拍。
- 选定变量遥测与查询并发、跨30秒和u16序号回绕、STOP、再查询及再次OTA。
- 动态安装方向/负载、外置磁力计和实际校准不是本轮自动验收项；没有测量写NOT_RUN。
