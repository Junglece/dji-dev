# 裁判系统Device契约

种子、云台与底盘的User目录统一为system/service/host/device/board；各自独立编译，实际设备、业务参数和协议由本工程维护。完整Device编译登记不等于设备自动启用，也不继承种子的实物验收。

适用：三个APP中的裁判Device。种子与底盘已创建接收任务，云台保留能力但未启用。依据用户提供的《RoboMaster 2026机甲大师高校系列赛通信协议V2.0.0（20260626）》串口协议及CRC附录。三者协议与公共实现一致；云台当前运行仍通过RobotLink读取转发结果，Bootloader不接入。

## 1. 职责与文件

```text
USART6 DMA/IDLE/错误
  → board/board_uart.c：字节缓存、进度、固定任务通知
  → device/referee/referee_link.c::Referee_Task
      Recover/Drain → FeedByte → 头CRC8/长度/整帧CRC16
      → DecodeMessage固定switch → 覆盖完整RefereeOutput
  → Service／Host通过Referee_GetOutput取得副本
```

referee_link.h定义接收结果/诊断、接收四接口及交互发送/状态两个入口；referee_link.c完整拥有字节组帧、协议解码、接收任务、队列和读取，不额外拆CRC、协议表、task、config或validate文件。公共UART不知道裁判协议。APP决定如何使用限额，不让设备直接限制电机、改功率预算、改APP许可或发火。

## 2. USART6一口两用

当前PG9 RX/PG14 TX，默认裁判常规链路115200 8N1。图传发送端接口为921600 8N1，二者不是同一波特率。切换是源码/工程配置，不是运行时自动探测：

1. 种子system/system_startup.h的SYSTEM_USART6_REFEREE_ENABLED=1：创建裁判结果队列和Referee_Task；=0：不创建，端口可交给其他Device。
2. 在本工程.ioc设置USART6.BaudRate，使用CubeMX生成；不手改usart.c。主机/OTA仍为USART1 921600，不跟着改变。
3. APP启动文件只绑定选定Device的唯一UART接收任务，不能让两个任务抢同一句柄。三个APP均有video_input Device，但本轮不创建图传任务；其运动映射和快捷键尚未接入；底盘比赛画面由Service的infantry_ui接入，复用现有裁判发送接口。

底盘固定启用USART6裁判接收；不增加图传自动探测。

Referee_Task通过任务参数取得APP静态const BoardUartId_e，不持有HAL句柄或DMA存储。实际句柄在Board，波特率归CubeMX；三路固定上下文各有独立512B循环DMA；保留现有武装临界区与错误处理，不新增恢复状态机。

## 3. 常规链路接收数据

| 命令 | 载荷字节 | 来源频率 | RefereeOutput_t成员与内容 |
|---|---:|---|---|
| 0x0001 | 11 | 1Hz | game：比赛类型、阶段、剩余秒、同步时间 |
| 0x0002 | 1 | 比赛结束 | result：胜负 |
| 0x0003 | 20 | 3Hz | hp：己方机器人及双方建筑血量、双方总伤害差 |
| 0x0101 | 4 | 1Hz | field：场地事件位图 |
| 0x0104 | 3 | 事件／1Hz | warning：等级、机器人、累计次数 |
| 0x0105 | 3 | 1Hz | dart：发射剩余秒、命中目标／次数、选定目标 |
| 0x0201 | 17 | 10Hz | robot_status：ID／等级／血量、冷却／热量上限、功率及弹速上限、供电位 |
| 0x0202 | 14 | 10Hz | heat：缓冲能量J、17／42mm热量；前8B保留 |
| 0x0203 | 12／16 | 1Hz | position：x／y米、正北为0的朝向角度 |
| 0x0204 | 8 | 3Hz | buff：回血／攻防增益、额外冷却量、剩余能量门槛位图 |
| 0x0206 | 1 | 事件 | hurt：装甲ID、伤害原因 |
| 0x0207 | 7 | 事件 | shoot：弹种、发射机构、实测射速Hz及初速度m/s |
| 0x0208 | 8 | 10Hz | ammo：17／42mm允许发弹量、金币、堡垒储备 |
| 0x0209 | 5 | 3Hz | rfid：32位检测位及额外6个隧道检测位 |
| 0x020A | 6 | 3Hz | dart_command：发射站状态、切目标／发射指令时的剩余秒 |
| 0x020B | 40 | 1Hz | ground_position：英雄、工程、3／4号步兵坐标；末8B保留 |
| 0x020C | 2 | 1Hz | radar_mark：标记与空中激光／反制状态位图 |
| 0x020D | 14 | 1Hz | sentry：兑换／复活位域、姿态位域、六种姿态剩余秒 |
| 0x020E | 1 | 1Hz | radar：双倍易伤机会／状态、加密／密钥状态位图 |
| 0x0301 | 6..118 | 触发，上行≤30Hz | interaction：内容ID、发送／接收者、0..112B内容 |
| 0x0303 | 12／15 | 触发及重发 | map_command：小地图目标坐标／目标ID、键盘值、来源ID |

21类消息只在各自合法帧到达时更新。received_mask表示曾成功收到，不代表仍新鲜；每个成员timestamp_us分别保留本消息的板端接收完成时间。Referee_GetOutput通过长度1队列Peek完整副本，所有消费者都可按需读取，不取走数据，不刷新时间。事件与交互数据只保留最新一条，不提供完整逐发或多机消息历史。

0x0204的cooling_extra_per_s是直接增加的每秒冷却值；energy_flags是多个能量门槛位，不能直接当百分数。0x0207是已发生射击的实测射速，不是射速许可；0x0208是允许发弹量，不是实测弹仓余弹。性能中的供电位也不替代应用输出许可。

V2.0.0存在两处长度矛盾：0x0203汇总16B、详细字段12B；0x0303汇总15B、详细字段12B。本实现分别接受这两种明确列出的长度，仅解析前12B已定义字段，不赋予多出字节物理意义；其余长度拒绝。实际硬件长度尚待现场确认。

0x0301交付交互头及原始内容，由使用该子协议的业务解释内容。referee_graphics负责图元/文本/删除的协议编码；Device不实现画面布局、自动开火、热量／功率决策；CAN转发归Service RobotLink。0x0305／0x0307／0x0308发往选手端，图传与雷达无线消息属于其他链路，不作为本端常规下行解析。USART6切换用途必须同步配置波特率与唯一接收任务。

## 4. 线格式与解析

A5 + data_length小端u16 + seq + CRC8共5B，再加命令小端u16、载荷和小端CRC16。CRC8反射多项式0x8C、初值FF，校验前4B；CRC16反射多项式0x8408、初值FFFF，校验除帧尾外全部字节；均无末异或。与本仓库主机帧不同，不复用主机CRC参数。

固定128B组帧缓存支持常规链路不超过127B的交互包；不承诺支持图传300B载荷。先验证头CRC再信长度，以宽度足够的长度运算避免溢出；坏头/坏CRC/超长从下一字节重新同步。合法未知命令消费整帧并计ignored，不改变输出。已知命令严格核对长度，旧13B的0201不按新版猜解。按字段偏移显式读取小端整数/IEEE754，不memcpy裸packed结构。

UART恢复/覆盖只清残帧，不刷新已发布数据；正常无限等待通知，既有UART恢复待定时短等20ms。不加协议超时复位、自动重建或看门狗。

## 5. 调用与调度

system_startup调用Referee_InitOutput并显式xTaskCreateStatic；任务默认优先级4、栈512 words。关闭或初始化失败只跳过裁判，不阻断主机/调度器。

```c
RefereeOutput_t referee;
if (Referee_GetOutput(&referee) &&
    (referee.received_mask & REFEREE_RECEIVED_STATUS))
{
    /* 消费者先判断robot_status.timestamp_us年龄，再使用chassis_power_limit_w。 */
}
```

设备不规定统一“在线100ms”：1Hz比赛状态与10Hz性能数据不能机械套同一超时。Referee_GetDiagnostics按需汇总解析计数、UART错误/丢字节与栈水位，不拥有控制权。

## 6. 验收

离线入口：tests/referee_regression.py、uart_rx_recovery_regression.py、uart_rx_arm_race_regression.py、app_startup_regression.py，均选择--app app。验证固定CRC向量、字段偏移、17B与旧布局拒绝、半帧/连续/噪声、CRC/长度错误、未知命令、缓冲边界、独立时间、回绕、Peek，以及UART恢复/三端口隔离和非主机失败继续启动。

已完成真实C解析离线回归273项及种子ARM构建0错误0警告。新增消息覆盖字段偏移、位域、短／长长度拒绝、两处文档长度兼容、127B交互跨批、CRC错误、独立时间、回绕与Peek。RefereeOutput_t为416B，原任务栈512 words不变；ARM链接器可追踪的Referee_Task最大调用深度792B，此值不是现场栈水位。

真实裁判模块接线、实际频率／丢帧、文档矛盾对应的实包长度及剩余栈：NOT_RUN。离线UART／RTOS替身和编译不作为实物PASS。

## 交互及UI发送

- referee_link.c：Referee_SendInteraction(sender, receiver, content_id, content, length)构造0x0301头、序号和CRC；content为0..112B，整帧15..127B。序号只在Board接纳后递增。发送者必须串行调用，并且Referee_Task已绑定对应端口；当前整帧DMA仅支持USART6。
- referee_graphics.c/.h：RefereeGraphics_Send自动选择1/2/5/7槽，未用槽NOP；RefereeGraphics_SendText发送15B图元+30B文本；RefereeGraphics_Delete发送删除层/全部命令。图元显式小端编码，不直接发送C位域或packed结构体。
- Board UartFrameTx_Submit复制一整帧到128B静态缓冲后启动DMA；忙时不接纳。UartFrameTx_GetState区分IDLE/BUSY/COMPLETE/ERROR，Referee_GetTxState读取设备端口状态；COMPLETE只代表UART发送完成，不能证明客户端显示。DMA错误后下一次提交先结束旧TX，再复用缓冲。
- UART DMA错误可能同时结束发送和接收；接收任务重武装前在临界区外调用HAL提供的AbortReceive，避免残留DMA忙。游标复位与重新武装仍在现有临界区内完成，不引入额外任务/状态机。
- 发送/接收端身份、客户端地址、全部0x0301合计不超过30Hz的预算、画面内容和重绘策略留在后续Service；此处不自动发送、重发或绘制。未添加UI管理器或新业务任务。

API接纳和硬件完成分开检查，例如单一UI服务先检查Referee_GetTxState，再按自己的预算提交一批图元；ERROR时本次画面状态不能视为已同步。未在本轮引入自动恢复/画面缓存。

本轮基础能力验收：三个APP均编译全部30个Device C/H文件，Keil为0错误0警告。图传40项（含独立完整摇杆/鼠标向量）、UI线格式194项、Board DMA所有权/错误收尾42项；既有主机FIFO63项、裁判接收273项、跨板裁判转发50项与UART武装竞态409项通过。云台/底盘各自源码亦通过新增协议/DMA测试及编译。现有Service、System和已有装配标定参数保持原字节；新增运行任务为0。实际图传型号、UI客户端显示与电气故障注入均NOT_RUN。

