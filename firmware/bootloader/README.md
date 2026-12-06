# Bootloader使用与开发说明

适用STM32F407IGH6、RoboMaster C型开发板。Bootloader是独立裸机固件，只负责启动判断、串口升级、镜像存储和跳转，不启动FreeRTOS或机器人业务。

## 1. 工程与依赖

| 项目 | 入口（相对本目录） |
|---|---|
| CubeMX | RM_F407_Bootloader.ioc |
| Keil | MDK-ARM/RM_F407_Bootloader.uvprojx |
| Target | RM_F407_Bootloader |
| 首次下载HEX | MDK-ARM/RM_F407_Bootloader/RM_F407_Bootloader.hex |
| BIN | MDK-ARM/RM_F407_Bootloader/RM_F407_Bootloader.bin |
| 链接脚本 | linker/RM_F407_Bootloader.sct |
| 公共协议 | ../../shared/boot_contract、protocol、codec |

现有工程使用Keil MDK和ARM Compiler 5.06 update 6。工具安装目录由本机配置；After Build的fromelf通过FROMELF_EXE、KEIL_ROOT或PATH查找，不写入个人盘符。
可直接编译仓库已有生成文件；只有修改硬件配置时才需打开对应ioc并重新生成。

本仓库不包含主机程序和ESP32固件。支持相同协议的主机可通过USB-TTL直连，或经ESP32透明桥使用同一串口协议。

## 2. Flash和RAM边界

| 区域 | 含首尾地址 | 限制 |
|---|---|---|
| Bootloader | 0x08000000..0x0800BFFF，48KB | 升级服务不得擦写 |
| 保留区 | 0x0800C000..0x0801FFFF，80KB | 当前未使用，不作NVM |
| APP | 0x08020000..0x080FFFFF，896KB | 升级唯一Flash目标 |
| Boot Request | 0x2001FFE0..0x2001FFFF，32B | 独立Load Region、UNINIT，软复位交接 |

硬件为F407扇区布局：0..2属于BL，3..4保留，5..11属于APP。不要照搬F103按页擦除。
普通RW/ZI、主栈和任务栈不得覆盖Boot Request。APP必须同时采用相同保留区与0x08020000向量基址。
保留区地址不是可在线修改的参数；改变布局必须同时修改两个镜像、链接脚本、共享常量、主机及验证工具。

## 3. 首次下载和日常升级

### 3.1 空板或Bootloader损坏

1. 在Keil编译Bootloader，确认无错误并检查Map不超过48KB。
2. 使用调试器把Bootloader HEX下载至0x08000000。首次写入BL不能依赖一个尚不存在的OTA服务。
3. 复位。APP为空时应停留黄灯慢闪，等待主机升级。
4. 编译[种子APP](../app/README.md)或对应业务APP，将其BIN经升级协议写入0x08020000。

日常OTA服务只写APP，不升级Bootloader自己。重新下载BL或改变其UART配置需单独安排有线维护，不由普通APP镜像替代。
不要求生成合并Factory镜像。调试器若执行整片擦除，会连同BL一并擦掉，随后须重新下载BL。

### 3.2 APP正常响应

主机连接→探测APP→请求ENTER_UPGRADE→APP维护态/安全输出→写Boot Request→软件复位→确认BL能力→传APP BIN。
主机升级前可尝试停流，但STOP确认不是进入升级的硬门槛；必须在确认BL就绪后才开始擦除/编程。
APP会尽力发送进入升级应答；主机不能只凭旧TCP连接仍开着就认定已经进入BL。

### 3.3 APP无法响应或APP无效

- 按住C板PA0用户键再上电/复位，保持到约2秒长按判定后进入黄慢闪；不是ESP32的BOOT键。
- APP向量非法时无需按键，BL自动留在等待升级。
- 只要已停留BL，可重新SESSION_START/IMAGE_BEGIN，不要求先让旧APP恢复。
- 若调试器下载了错误的BL、按键接线/电平错误或CPU在外设初始化前异常，APP的OTA救援不能解决这些情况。

## 4. 接线与灯效

USART1：TX PA9、RX PB7，921600、8N1，无流控。USB-TTL使用合适电平，TX/RX交叉且共地；ESP桥UART也必须配置同一速率。
用户键PA0低有效。红PH12、绿PH11、蓝PH10高有效，黄色由红+绿同时点亮。

| 现象 | 含义 | 下一步 |
|---|---|---|
| 黄慢闪，500ms亮/500ms灭 | 等待主机开始或重开升级 | 探测后上传APP BIN |
| 绿快闪，100ms半周期 | 擦除、接收或验证阶段 | 等待本阶段应答，不抢发数据 |
| 红快闪，100ms半周期 | 本轮会话失败，仍留在BL | 读取主机错误，重新开始会话 |
| 正常上电短暂无灯后APP灯型 | BL放行可信向量并跳转 | 通过APP查询确认业务启动 |

红慢闪枚举当前未使用。正常上电和升级成功不为灯效停留；升级成功直接跳APP，不再次复位。
擦Flash可能使CPU取指暂时阻塞，灯会停在当时电平；灯停住不单独证明死机。
APP的三次分组红灯来自APP启动阶段诊断，不能按Bootloader红快闪解释。

## 5. 启动及升级执行链

```text
Reset → main：HAL/Clock/GPIO/DMA/USART1初始化
  → BootState_Init
      BootLed_Init → UpgradeSession_Init → 消费Boot Request
      → 按键强制判定 → 必要时检查APP的两个向量字
  → BootState_Run（永久裸机循环）
      更新LED
      CHECKING → 等待升级，或READY_TO_BOOT
      等待时调用UpgradeSession_Poll
      DONE → BootJump_Cleanup → BootJump_ToApplication

USART1单字节IRQ → 256B环形缓冲 → 主循环取字节
  → FrameParser_Push → Session_Dispatch
  → ota_messages解码 → 会话校验 → ImageStore → FlashPort
  → 协议应答 → USART1同步发送
```

环形缓冲有效容量为255字节。完整协议帧可以大于缓冲，因为主循环边接收边解析；主机必须锁步发送，不在擦除中持续灌数据。
ISR仅写字节/故障位并重挂接收，不操作解析器或Flash。裸机主循环一次最多处理一帧，擦除/验证阶段在下一轮Poll执行。
BL UART重挂失败的进一步处理仍属已知待验证边界，本说明不把它写成已有自动恢复能力。

## 6. 文件和函数职责

| 文件（User下） | 主要入口 | 职责 |
|---|---|---|
| boot/boot_state.* | Init、Run | 启动判定、七状态、LED映射与主循环 |
| boot/app_verify.* | IsValidMsp、IsValidResetHandler、CheckImage | SRAM/Thumb/地址边界、整镜像CRC |
| boot/boot_jump.* | Cleanup、ToApplication | 关中断/停外设、清NVIC/SysTick、设置VTOR/MSP及入口 |
| service/upgrade_session.* | Init、Poll | 系统/OTA消息、操作号、阶段和错误响应 |
| service/image_store.* | Begin、Write、Finalize、Reset | 唯一镜像写入生命周期；Reset只清RAM上下文 |
| service/upgrade_uart_port.* | Init、ReadByte、Send | 字节缓冲与发送，不认识镜像 |
| board/flash_port.* | EraseSector、Program、Verify、Crc32 | F407扇区几何及仅APP范围内的硬件操作 |
| board/boot_button.* | ForceEntryRequested | 轮询消抖及上电长按 |
| board/boot_led.* | SetPattern、Tick | 非阻塞灯型推进 |

BootState_e描述启动决定及灯效；UpgradePhase_e描述会话执行阶段。只在boot_state.c映射，不能让两层互相改私有状态。
FlashPort结果、ImageStore结果和ProtoStatus是不同层的结果码，映射在升级会话边界进行，不直接强转混用。
Bootloader不得include APP、设备、FreeRTOS或运动代码；公共契约只在shared维护。

## 7. 主机要遵守的升级流程

详细布局以[升级协议](../../docs/architecture/RM_F407_Bootloader升级协议_v0.1.md)及shared/protocol为准。

1. BIN用0xFF补齐到4字节边界，长度512B..896KB；计算补齐后整镜像CRC32。
2. SESSION_START（0x01）读取协议版本和最大块大小512B。
3. IMAGE_BEGIN（0x10）声明profile、size、crc32、version、block及reserved=0，共20B。
4. 等待擦除完成的OK应答，并保存返回的op_id；此时才可发第一块。
5. IMAGE_DATA（0x11）使用该op_id、value=offset，块长为4的倍数且不超过声明block。逐块等待ACK并核对next_offset。
6. IMAGE_END（0x12）再次声明同一size和crc32，共8B；等待完整CRC/向量复核和提交完成。
7. 设备OK后直接跳APP；重新查询设备、重新加载本APP变量目录，不能用BL响应证明APP业务已启动。

信封16B、CRC16尾2B，所有多字节协议字段小端。seq是一帧序号，op_id是一次镜像操作号，msg_id是消息功能号；三者不是同一个“ID”。
profile和version当前会解码保存，但不实施板型匹配或防回滚。主机负责选择正确APP，不能靠ESP发现区分种子、云台或底盘。

## 8. 首块和掉电边界

首块暂存在RAM，其余块写Flash并读回。收齐后以“RAM首块+Flash其余”计算CRC，检查MSP与复位入口；先写首块余下字节，最后写初始MSP，再复核Flash。
这样可减少升级中途执行半写镜像的风险，但不是A/B备份、旧版本回滚或任意掉电条件下的绝对保证。
开始擦除后旧APP可能已不可用。断电/复位不支持续传，重新启动完整升级即可；通常无效向量会让BL留在升级入口。
上电仅检查向量合理性，不重算CRC，也没有持久镜像元数据；“能启动”不等于每次上电都验证了所有Flash字节。

## 9. 失败和排查

| 情况 | 处理 |
|---|---|
| 无响应或帧CRC错误 | 主机有界重发，先排除端口占用/链路问题 |
| offset超前 | 按设备返回的期望偏移核对；不要盲目继续递增 |
| 重发内容冲突 | 停止混用镜像/块参数，重开完整会话 |
| 擦除、CRC32、向量或提交失败 | 本轮不成功，不跳APP；保留查询及重开入口 |
| 残帧超过2秒 | 活动传输结束本轮；无传输时丢残帧继续等待 |
| 帧间主机停顿 | 解析器为空时不按残帧超时取消会话 |

正常请求应答沿用seq；会话失败可另外发SESSION_FAILED。失败状态可保持红快闪，收到新的SESSION_START回到等待，不自动重试。
当前BL将解析器负错误回复为ERR_CRC16，尚未按CRC/长度分别映射；不要用这个状态码单独断言物理链路一定丢包。
主机常规等待/擦除等待参数以protocol_ids.h为准；设备UART单次发送超时独立于主机等待。

## 10. 开发、发布和验收

- 新消息先明确payload、seq/op_id/状态及重发语义；内容编解码放对应*_messages，不在会话里散写偏移。
- 修改Flash范围、Boot Request或跳转顺序必须同时审阅APP契约，不能只让BL编译通过。
- 查询/重开入口不能被普通业务参数、调试目录或遥测STOP确认阻断。
- CRC只检查传输/存储错误，不是身份认证或签名；当前链路没有升级授权和防回滚，仅用于受信任连接，不直接暴露到公网。
- 按[代码规范](../../docs/development/coding_conventions.md)和[发布检查](../../docs/development/公开发布检查.md)维护，不提交本机日志、地址、缓存或调试器序列信息。

编译后从仓库根运行tools/verify_p0.ps1，检查BL及已构建APP的Map、生成区和Boot Request。若只构建种子，使用-App app；BL Map始终参与检查。
真实升级验收须覆盖：APP→BL、无APP启动、按键强制、重复块/错误偏移、CRC失败后重开、正常升级后APP响应，以及约定的中断/复位场景。
离线编译或协议单元测试不能替代串口重挂、物理Flash时序、掉电和硬件跳转测试；未执行项记NOT_RUN。
