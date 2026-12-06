# 种子User目录速查

目标RM_F407_Seed_App。完整使用、构建及复制步骤见[种子说明](../README.md)。种子不创建电机实例，不提交电机组或板间运动命令。

## 五个职责目录

| 目录 | 文件与职责 |
|---|---|
| system | system_startup集中初始化清单、全部任务栈/TCB/创建；system_state管理阶段与输出许可；system_boot完成VTOR/升级交接；task_system维护灯与按键 |
| system | system_timebase_1mhz提供TIM2时间读取；service_timebase_1khz提供TIM7通知、实测dt与诊断，两者不是业务任务 |
| service | task_control拥有Control_Task循环及逐拍业务顺序。新运动逻辑和自己的参数放此处，不放调试、升级或其他模块任务创建 |
| host | host_link接收/组帧/诊断；host_requests处理完整请求；host_tx编码/等待；host_debug集中目录/读写/遥测取样发送 |
| host | host_parameters仅两项通信RAM参数；host_debug_exports选择本工程观测项及setter适配，不另存业务参数 |
| device | 按设备名平铺：bmi088、dbus、dji_motor、dm_motor、referee、video_input、button、led；拥有各自协议/算法/结果，必要时拥有任务循环 |
| board | board_system提供CPU/定时硬件；board_spi统一片选空闲/事务，board_gpio、board_can、board_uart、board_irq拥有实际映射、HAL/DMA/IRQ及必要收发任务 |

任务创建归System，任务循环留在真正所有者。所有模块可以按职责使用FreeRTOS；不按“有没有任务”划分目录。设备目录止于设备名，文件前缀区分职责，不增加空层或转发壳。
Device/System/Host/Service使用不泄露厂商类型的Board接口；换实际引脚/总线/CPU硬件改Board及生成配置，换寄存器/字节协议改Device，换整机控制改Service。

## 启动与一拍执行

```text
main → SystemStartup_InitAndCreateTasks → osKernelStart
     → 各任务自己的入口/循环

Control_Task:
ServiceTimebase1kHz_Start → SystemState_SetActive
循环：Wait → 业务Step（种子为空）→ HostDebug_TelemetryStep → EndPeriod
```

默认八个自有任务另加CubeMX空Spare，栈/优先级与详细通知链见[任务链路](../../../docs/development/任务启动与通知链路_现行.md)。
USART6裁判默认启用，开关SYSTEM_USART6_REFEREE_ENABLED在system/system_startup.h；禁用后可将USART6配置为921600并启用VideoInput_Task；图传Device已包含，但本工程未创建该任务。

## 后续改动落点

- 新运动：service新建业务及就近配置；system_startup接初始化；task_control显式接Step；Keil登记新增C。既有设备不必修改。
- 新观测/调参：host_debug_exports导出类型/单位/权限/范围与owner setter；PC枚举目录，不维护逐变量名单。参数真源仍归原业务。
- 安装/校准：config_bmi088保存实际参数；种子固定零偏0、单位安装阵。实际SPI/片选在board_spi，逻辑端点绑定在system_startup。
- 灯/按键：Board保存引脚/极性；Button产生消抖事件；Led执行静态有效灯型；task_system选择灯型和长按升级含义。
- CAN RX按bus/ID保存原始帧，Device按自己频率解析。结果使用官方长度1Overwrite/Peek完整副本；不引入Blackboard。

先读[架构与开发说明](../../../docs/README.md)及[开发入口](../../../docs/development/APP控制模块开发入口.md)。六个APP均包含完整Device，各自System选择启用项，保留独立业务与装配参数。
离线回归与Keil构建不证明当前实物时序、栈、OTA或动作通过；本轮未操作设备。

## 可用但未启用的设备

所有Device源码都已登记编译；增加业务时直接在本工程System初始化/创建所需任务，无需从种子迁移文件。当前运行任务保持原清单；VideoInput未启用，裁判UI未发送。安装方向/标定值在各自config_bmi088，不因公共实现同步而覆盖。Referee与VideoInput必须选择不同端口或择一启用，波特率先在.ioc配置并由CubeMX生成。

## DJI fixed-slot API

DJI Device uses dji_motor.c, dji_motor.h and dji_motor_config.h. Each Service initializes fixed CAN/M-or-GM/1..4 addresses, updates feedback and calculates through SetPidSpeed, SetPidPosition or SetEffort. task_control submits both buses once. Power participation is configured per motor; a 0 W board budget bypasses scaling. Submit optionally returns the current power result to its Service; only motor_test retains Deinit. See [the API contract](../../../docs/architecture/RM_F407_大疆电机库与调用契约_v0.1.md).
