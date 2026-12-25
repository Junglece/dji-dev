# DBUS与第一条遥控Yaw链路

现行：2026-10-21。yaw始终惯性自稳；右拨杆中档底盘跟随云台，波轮出死区人工小陀螺、回中恢复跟随。pitch仍为机械单圈双环。Generic 云台左拨杆的摩擦轮/拨盘映射见 [云台 User 说明](../../firmware/generic_omni_infantry_gimbal/User/README.md#摩擦轮与拨盘)。

## 1. 文件与所有者

| 文件 | 工作 |
|---|---|
| 种子board/board_uart.* | 三个私有接收上下文：USART1主机、USART3 DBUS、USART6裁判，HAL回调按句柄分派 |
| 云台board/board_uart.* | USART1主机、USART3 DBUS两路私有接收上下文 |
| device/dbus/dbus.h | 最新完整DbusOutput及公开API |
| 种子与云台device/dbus/dbus.c | 一处完成字节接收、18B解码、跨批拼帧与结果发布；解析函数私有 |
| service/gimbal_control.* | 两轴绑定、默认PID、行程/方向配置、Yaw惯性双环及Pitch机械双环 |
| service/operator_command.* | 原始DBUS映射、归一化与统一操作指令发布 |
| service/chassis_command.* | 云台系平移转底盘系、实际夹角跟随PD与底盘命令 |
| service/robot_link.* | 底盘/小电脑/裁判相关消息的编码、接收与解码 |
| system/system_startup.c | main初始化对象并直接静态创建任务 |
| service/task_control.c | Control_Task按TIM7周期调用GimbalControl_Step，再提交CAN1/CAN2电机组并执行板间收发 |
| host/host_debug_exports.c | 目录与权限见调试变量契约；电机PID及跟随Kp/Kd分别调用所属owner |

外设已由当前.ioc生成：USART3 100000、9位含偶校验/1停止位、PC11 RX、循环DMA、IRQ优先级7。USART1仍921600 8N1；本轮不手改CubeMX生成代码。

种子DBUS只保留dbus.c/.h：公开头只依赖标准整数类型；C内按私有状态、字段解码、流组帧、任务、初始化/读取排列。Dbus_Decode、DbusParser_Push为私有函数，直接使用任务提供的有效缓冲，不重复检查这些内部指针；公开GetOutput保留空指针检查，帧内字段校验不变。离线夹具在同一翻译单元测试私有解析，不为测试对外导出。任务遇到UART恢复或覆盖时直接清parser.count，丢弃残帧但保留已发布结果，不为一个字段另设重置函数。任务只保存解析计数与句柄，诊断按需读取公共UART和栈，不每轮扫描栈。公开结果/诊断布局、18B解码、物理映射、时间与队列语义不变。云台采用相同DBUS实现，运动参数仍由其Service保存。

## 2. 实际调用链

```text
USART3 DMA/IDLE/错误
 → Board UART回调（board_uart.c）
 → 该USART3上下文进度/恢复请求 + 通知Dbus_Task
 → 种子dbus.c::Dbus_Task循环：Recover/Drain
 → 同文件私有DbusParser_Push → Dbus_Decode
 → 一次Overwrite完整DbusOutput

TIM7 → service/task_control.c::Control_Task
 → GimbalControl_Step
    → yaw/pitch DjiMotor_UpdateFeedback
    → Dbus_GetOutput + 本消费者100ms年龄判断，超时后等待新帧序号
    → 档位/IMU有效位与年龄 → 捕获或积分yaw惯性航向目标
    → IMU角度/已补偿角速度同向变换 → APP GimbalPid_Step航向外环 → 角速度内环
    → DjiMotor_SetEffort(yaw)立即计算（无许可时Stop）
    → pitch捕获当前位置/右竖杆积分目标/330经0到10度限位
    → DjiMotor_SetPidPosition(pitch, 目标, 实测dt)立即计算（无许可时Stop）
 → 重读APP许可 → 统一DjiMotor_Submit
 → RobotLink_Send → RobotLink_Receive
```

DBUS没有CRC和同步字；18B检查通道±660、拨杆1/2/3、鼠标按键0/1及滚轮11位。非法窗口右移一字节寻找下一候选；HAL错误/缓冲覆盖清半帧。字段合理性不能保证发现所有噪声，也不能冒充带CRC协议。实物映射必须先只读核对。

## 3. 当前运动规则

- yaw：GM6020 CAN1 ID1，反馈0x205，电压命令0x1FF槽1，24V。所有运行阶段都采用IMU航向及同参考系角速度双环；机械单圈角只用于底盘追随误差和平移坐标旋转，不锁电机编码器位置。
- yaw电压指令限幅为±25000。速度环归一化输出限于±1，乘25000换算为CAN电压指令。

- pitch：GM6020 CAN2 ID2，反馈0x206，0x1FF槽2。位置外环用编码器单圈绝对角，速度内环用电机角速度。测得最高330度、最低10度，跨0共40度；只限制本轴目标，不改变yaw。
- yaw PID默认速度0.1/0.5/0、位置100/30/5（按Kp/Ki/Kd排列），真源为gimbal_control.c的YAW_SPEED_PID_CONFIG/YAW_POSITION_PID_CONFIG；上/中档共用同一惯性反馈及PID，不切参考系。目标变化与外环限速15rad/s，目标超前实测航向限±160°；ch0、死区20、遥控方向-1。回中保持，不添加前馈。
- 输入有效且APP许可时解锁；右拨杆上/中档均运行yaw/pitch，下档STOP。yaw每次从停止进入运行捕获当前IMU朝向，位置目标和反馈同属控制坐标并按2pi取短差；pitch捕获机械角。上中档互切不重新捕获目标。pitch右竖杆ch1正值抬头，目标变化上限5rad/s，回中保持。
- 底盘平移使用左摇杆：ch3前后（前推为正）映射云台系Vx，ch2左右（右推为正）取反映射云台系Vy；Vx前正、Vy左正。逐轴去死区后，XY合长度大于1才同比缩小到单位圆；圆内保留原幅度，不能把任何非零输入强制变满速。两轴共同乘operator_command.c的OPERATOR_MAX_VELOCITY_MM_S（默认3750mm/s），任意方形边界满推的合速度相同，方向比例不变。随后按yaw关节角旋到底盘系发送，底盘不再交换轴或二次旋转。i16截断允许不超过约2mm/s量化差。底盘0.8增益后满推约3m/s；底盘在逆解前再同比限制XY合速度到CHASSIS_TRANSLATION_MAX_M_S=3，其他轮速/功率限制仍可降低最终速度。滚轮Wz及右杆yaw/pitch映射不受影响。
- 上档FREE：yaw惯性自稳，波轮控制底盘旋转，回中Wz=0。中档波轮出±20死区为SPIN，yaw仍惯性自稳；回中为FOLLOW，底盘按当前最短机械夹角追随枪口方向。右横杆改变云台航向目标，不直接拿目标变化驱动底盘，需云台实际转出夹角后底盘才跟随。
- FOLLOW：Wz=CHASSIS_FOLLOW_DIRECTION*(follow.kp*e+follow.kd*电机相对角速度)，最终限±6rad/s。e为WrapSigned(电机单圈角-YAW_FORWARD_RAD)，夹角2度内只令P项为0，D仍参与阻尼。相对角速度直接用motor_speed_rad_s，不差分编码器；追近时e导数为负，D降低旋转请求。Kp默认5/s、范围0..50；Kd默认0.2、无量纲、范围0..5；默认值/范围在chassis_command.h，活动值与计算在chassis_command.c。Kd=0保持原纯P行为，不改变yaw自身位置Kd=5，不增加机械锁定/ALIGN/heading.kp。
- GimbalControl每拍计算两轴；RobotKinematics发布实际姿态，ChassisCommand旋转平移坐标并计算追随Wz；RobotLink取最终命令编码0x100。上中档/波轮切换不插STOP、不重捕航向、不切反馈参考系；停止/反馈无效仍按既有规则处理。
- 人工波轮满幅输出约±2圈/s（operator_command.c的OPERATOR_MAX_WZ_MRAD_S为12566mrad/s）；跟随PD仍独立限±6rad/s。底盘保留30rad/s²旋转斜坡，从0到6rad/s需0.2s、到2圈/s约0.419s，不新增云台斜坡、任务、CAN模式位或重复闭环。
- yaw角度与角速度同时乘YAW_IMU_DIRECTION=-1，沿用旧代码芯片+X为yaw正向的约定；由逆时针记录确认的新IMU yaw正向与芯片X相反。现有记录没有编码器通道，电机反馈实际极性不冒充已验证。
- IMU结果不存在、姿态无效、角度/角速度非有限或年龄达到10ms：仅yaw STOP、清跟踪；恢复后重新捕获当前航向，不切回编码器控制，不影响pitch。电机反馈达到100ms离线同样停止该轴并清跟踪。
- DBUS达到100ms失联、APP维护禁止：两轴STOP。pitch反馈离线清当前跟踪状态，合法反馈回到运行条件后重新捕获当前位置；没有额外恢复状态机。
- 新反馈恢复/离线零输出仍由单电机库负责，不加另一套电机PID或任意主机续期。
- 当前目录导出pitch速度/位置Kp和yaw两环Kp/Ki/Kd的RAM修改；模式和速度/位置目标支持单次读取。
- gimbal_control私有持有两台实例；公开Get复制结果，不返回可写实例。默认PID真源在service/gimbal_control.c，两个pitch Kp经命名的owner接口修改，PC不直接写实例。
- pitch位置Kp为400/s，速度Kp为0.0196608，两环Ki/Kd均为0。外环速度限10rad/s，电压指令限±25000。速度环PID与重力前馈相加后按±1限幅。Kp可在RAM调整。

## 4. 安装参考

原始encoder_counts用于机械参考；DjiMotor连续角从上电首帧建立相对零点，二者不能混用。
单次读值直接返回motor_single_turn_rad换算的度数[0,360)，不是启动相对角。pitch在APP内部以-30..10度表达行程限位，但发布给设备的目标仍为[0,360)绝对角；PID最短圆周差与测量微分均跨0连续，不依赖启动累计角。
原始参考必须记录型号/总线/ID、人工摆位、样本范围和时间。不直接把原始计数写进shaft_zero_rad；那是连续角侧零偏，含义不同。
pitch最高330度、最低10度由用户测量提供；右竖杆物理方向、负载保持、稳定与端点仍由用户下载新镜像验证。目标限位不替代机械防撞，首测在行程中部轻推。

## 5. 验收

种子Device离线：dbus_device_regression验证公开头无HAL依赖及私有解码、合法/非法字段、跨批拼帧、噪声重同步、恢复/覆盖清残帧、多消费者Peek、陈旧结果不续期和按需诊断；UART/RTOS使用替身，不代替硬件或并发验收。
云台应用离线：dbus_yaw_regression、uart_rx_recovery_regression、host_debug_regression及相关电机/APP/CAN/UART/IMU回归。实际修改工程须通过Keil构建和链接检查。
实物由用户执行：当前镜像OTA、核对ch0/左右拨杆、STOP/运行/断遥控重连、两轴反馈与对应CAN命令、低幅正反运动、状态查询的dt/漏拍/WCET/栈。
仅下载与静止读数不算正反动作或物理断线验收通过。
