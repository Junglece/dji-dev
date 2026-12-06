# RM F407 Bootloader升级协议

> 版本：v0.2
> 状态：常量与消息编号已按实现固定（固件为定义真源，上位机镜像同一线格式并以固定向量核对）

## 1. 范围与真源

适用于本仓库F407 Bootloader及其APP。信封/编号见shared/protocol/frame与protocol_ids，各载荷见system_messages/ota_messages；执行语义见upgrade_session和image_store。首次下载、救援和文件职责见[Bootloader使用说明](../../firmware/bootloader/README.md)。

## 2. F407分区契约

```text
Bootloader  0x08000000..0x0800BFFF  48KB
Reserved    0x0800C000..0x0801FFFF  80KB（当前未分配）
APP         0x08020000..0x080FFFFF  896KB（完整可链接区）
```

## 3. 镜像校验

- 首版不在 Flash 尾部保存镜像元数据；APP 使用 `0x08020000..0x080FFFFF` 完整可链接区。
- 镜像长度、CRC、目标 Profile 与固件版本改由升级会话在线携带（IMAGE_BEGIN）并在 IMAGE_END 对账，不落盘。

## 4. 上电行为与镜像校验时机

- 上电不重算整镜像CRC、不读持久镜像元数据；仅做两个向量字的合理性检查。按键强制、Boot Request软请求或向量不可信时停留Bootloader，其余直接跳APP。
- 但上电会先过一次**向量可信度门槛**（只读初始 SP 与 Reset Handler 两个字，见 ADR-004）：向量非法时以 `APP_INVALID` 停留 Bootloader，避免执行 `__set_MSP(0xFFFFFFFF)` 直接 HardFault。
- 镜像合法性只在升级收尾（IMAGE_END）或显式校验时检查，顺序为：镜像长度边界、初始 SP 合法 RAM 区、Reset Thumb 位与镜像范围、整镜像 CRC 对账。任一项失败即本次升级不完成、不跳转并停留 Bootloader。

## 5. 帧格式（通用信封，APP 与 Bootloader 共用）

多字节字段一律小端；帧头固定 16 字节，帧尾 2 字节 CRC。

```text
+0   u16 magic   0x5AA5
+2   u8  msg_id  消息号
+3   u8  status  请求恒 0；响应填状态码
+4   u16 seq     帧序号，响应原样回传
+6   u16 length  payload 字节数（<= 1024）
+8   u32 op_id   会话/操作号
+12  u32 value   msg_id 相关：offset / 能力 / 期望值 / 实测值
+16  payload
+16+length u16   CRC-16/CCITT-FALSE（poly 0x1021、init 0xFFFF、不反射、不取反），覆盖 [0,16+length)
```

- 信封与消息内容无关：OTA 与今后的调参/状态/遥测共用同一个编解码器。512B 只是 IMAGE_DATA 的块大小约定，不是信封上限。
- 定义位置：`shared/protocol/protocol_ids.h`（消息号、状态码与通用上限）、`shared/protocol/frame.{h,c}`（信封编解码）、`shared/protocol/system_messages.{h,c}` 与 `ota_messages.{h,c}`（具体Payload字段及显式小端编解码）。
- 分层顺序固定为“帧完整性 → 消息Payload解码 → 会话状态/参数校验 → 镜像存储”。`ota_messages`不检查APP地址或会话状态，`upgrade_session`也不再手写`payload[16]`一类布局偏移。

## 6. 消息号段与编号

```text
0x00..0x0F  系统/会话   0x01 SESSION_START  0x02 ABORT  0x03 PING
                        0x05 ENTER_UPGRADE
0x10..0x2F  OTA        0x10 IMAGE_BEGIN  0x11 IMAGE_DATA  0x12 IMAGE_END
                        0x13 SESSION_FAILED（BL 主动发出）
0x30..0x3F  设备识别（预留未实现）
0x40..0x7F  调参/状态/遥测（由APP实现，Bootloader不实现）
0x80..0xFF  响应 = 请求号 | 0x80
```

payload 约定：

| 消息 | 方向 | payload |
|---|---|---|
| PING / SESSION_START 响应 | BL/APP → 主机 | `{u16 协议版本, u16 数据块上限}` = 4B |
| ENTER_UPGRADE | 主机 → APP | 空；APP 回 OK 后写 Boot Request 并复位 |
| IMAGE_BEGIN | 主机 → BL | `{u32 profile, u32 size, u32 crc32, u32 version, u16 block, u16 rsv}` = 20B |
| IMAGE_DATA | 主机 → BL | 数据块（4 ~ 512B 且 4 字节对齐，不超过 IMAGE_BEGIN 声明的块大小）；`op_id` + `value=offset` |
| IMAGE_END | 主机 → BL | `{u32 size, u32 crc32}` = 8B |
| SESSION_FAILED | BL → 主机 | `{u32 失败原因, u32 相关值}` = 8B |

## 7. 状态码

```text
0x00 OK          0x01 帧CRC16错    0x02 不支持的消息  0x03 长度非法
0x04 状态不接受  0x05 参数非法     0x06 操作号不匹配  0x07 偏移超前
0x08 块内容/声明冲突 0x09 镜像长度非法 0x0A 擦除失败   0x0B 写入/读回失败
0x0C 整镜像CRC不符 0x0D 向量非法   0x0E 单帧超时      0x0F 设备内部错误
```

本节状态码与第 9 节超时表均以 `shared/protocol/protocol_ids.h` 为准。
该文件末尾还记录了**真机捕获的固定线格式向量**（PING 请求/响应各一条），上位机 `protocol.py --selfcheck` 对同一向量逐字节断言；改动线格式必须同步这两处。

`0x08`覆盖重发块内容冲突以及IMAGE_END与IMAGE_BEGIN声明不一致；两者均返回当前期望偏移。

## 8. 升级消息流程

```text
SESSION_START -> (响应 OK)
IMAGE_BEGIN   -> 设备擦除覆盖到的扇区 -> (响应 OK + op_id)
IMAGE_DATA x N 锁步，逐块写入后读回 -> (响应 OK + next_offset)
IMAGE_END     -> 重算整镜像 CRC32 + 向量校验 -> (响应 OK) -> 跳转 APP
```

- **IMAGE_BEGIN 的响应在擦除完成之后才发出**，因此主机在收到它之前不得发送数据：擦写期间闪存总线会停顿 CPU 取指，任何接收方式（含 DMA）都会丢字节。这也是取消 READY_FOR_DATA 额外消息的原因。
- 只擦镜像覆盖到的APP扇区，size之后旧数据不参与本轮CRC；不能据此声明CPU绝不会跳到镜像外或不存在任意内存错误。
- `image_size` 必须是 4 的倍数：上位机把 `.bin` 用 `0xFF` 补齐到 4 字节边界后，以补齐后的长度与 CRC32 上报（补 `0xFF` 等于擦除态，写入等于空操作）。
- IMAGE DATA 携带 operation id、offset 与数据；统一帧 CRC16 负责传输校验，写 Flash 后逐块读回，不额外增加块 CRC32。
- 每块响应返回 next expected offset。相同块重发且 Flash 内容一致时幂等成功；内容冲突或超前偏移返回明确错误与期待 offset。
- 首块留在RAM，其余块写Flash并读回。IMAGE_END核对size/CRC后，以RAM首块加Flash其余部分复算CRC并检查向量，先写首块余下内容、最后写初始MSP，再检查完整Flash镜像；通过后跳转，不写持久元数据。
- 失败不跳转 APP 并停留 Bootloader；第一版不支持断电或复位续传；升级不修改保留区。

## 9. 失败、重传与重开会话

- **错误分类**：帧级可重试（无响应、CRC16 错）重发同一帧；块级可重试（写入/读回失败）重发同一块；需回退（偏移超前、块内容冲突）按响应中的期望偏移继续；其余为会话级失败。
- 重试次数与等待策略由主机决定；设备保留本操作RAM状态，同块同内容重发幂等，不自动发起重试。复位或掉电后不能续传。
- 会话异常终止时先回复当前请求错误（若有），再主动发SESSION_FAILED；保留FAILED阶段及红快闪，同时继续接受查询和重新开始。相关值按错误语义为实测CRC、偏移或残帧长度。
- **失败后设备刻意不复位、不跳 APP、不自动重试**：主机直接重发 SESSION_START/IMAGE_BEGIN 即可（IMAGE_BEGIN 本身会重擦），全程不需按键、不需断电、不需经过 APP。设备不点按钮就一直停在等待状态。
- 超时：设备侧的 2 秒基线**只在帧解析器里确实缓存了残帧时**才计时——锁步协议两帧之间允许主机等待响应或人工停顿，解析器为空时不能取消会话。残帧超时的处理分两种：活动会话中终止本轮并报失败；尚未开始传镜像时只丢弃残帧、继续等待主机（否则一次中途拔线会让后续 SESSION_START 永远卡在旧帧之后）。
  主机侧普通响应 3 秒，IMAGE_BEGIN/IMAGE_END 响应 30 秒（含擦除与整片 CRC 计算）。

## 10. Bootloader进入方式

- 正常入口：APP收到ENTER_UPGRADE后进入维护态并停流，经主机发送所有者尽力回复OK，再执行板级安全态/维护、短调度等待、写Boot Request和软件复位。Bootloader消费并清除请求；发送失败不阻止进入BL。
- 救援入口：复位时用户按键稳定后持续按住2秒，强制停留Bootloader。正常未按键只做消抖，不等待长按门限。
- 除按键与 Boot Request 外，APP 向量可信度门槛失败时停留 Bootloader 等待重新升级。
- 第一版取消APP有效时的固定200ms串口侦听窗口；不使用裸AA BB，也不让主机抢上电时间。运行APP无法软请求时使用上电按键救援。
- 按键上电长按只作为强制升级入口；APP也可通过主机命令写Boot Request后软进入Bootloader。
- Boot Request固定占用 `0x2001FFE0..0x2001FFFF` 共32B，由APP和Bootloader链接脚本共同声明为NOLOAD/UNINIT并做构建检查；普通RW/ZI、堆和栈不得覆盖。它只用于软复位交接，不承诺掉电保持。

## 11. 状态机与LED

现行 Boot State 为 CHECKING、WAITING_UPGRADE、ERASING_APP、RECEIVING_IMAGE、VERIFYING_IMAGE、READY_TO_BOOT 和 ERROR。Boot Reason 记录正常上电、APP 请求、按键强制和 APP 无效。

- 主动等待升级为**黄色慢闪**（500ms 半周期，黄=红+绿同时亮）；擦除、接收和验证为绿色快闪（100ms 半周期）；普通上电不点灯。
- 等待升级**不区分进入原因，一律黄色慢闪**：按键强制、APP 软请求、APP 无效三种情况的恢复动作相同，都是重新发起升级。
- 会话级 Flash 或镜像校验失败时红色快闪；可重试帧 CRC、序号和 offset 错误只返回协议错误，不升级为严重灯效。红色慢闪保留为**预留灯型**，当前无状态使用。
- 会话失败后停在红灯快闪等待主机重新申请；收到新的 SESSION_START 后回到黄慢闪。
- 升级会话完成整镜像校验且无进行中 Flash 操作时才进入 READY_TO_BOOT。普通上电立即清理并跳转，不为灯效等待；升级成功同样立即清理并跳转 APP（**不回复位**：避免上电按键仍被按住时又回到等待升级）。
- Bootloader升级成功后直接跳APP。APP系统任务的启动灯型为绿灯双闪-停顿三组（100/100/100/700ms），随后转2Hz心跳；灯型不是所有业务就绪证明。
- 主动进入与按键强制等待均不自动退出。蓝灯不在Bootloader中使用。

## 12. 阶段状态

P1 已实现：USART1 帧收发（单字节接收中断 + 环形缓冲）、升级会话状态机、按键与上位机命令两个进入入口、擦写读回与整镜像对账、失败重开。上位机侧见同级 `..\host_tool`（纯协议层 / 传输层 / OTA 服务层 / CLI，GUI 复用同一核心）。

APP已实现状态、两项通信RAM配置、IMU/姿态和变量目录/选定流；这些不是Bootloader功能。当前没有签名、身份认证和防回滚，CRC不等于授权。

调参/状态/遥测复用同一信封，各自payload由对应*_messages定义，不把无关字段加入ota_messages，不建未使用的TLV或动态注册框架。

首版标准构建不生成Bootloader与APP合并的Factory镜像。Bootloader下载镜像、APP调试产物和APP升级包分别生成；未来批量生产需要时再增加可选合并工具。

## 13. 上位机如何找到设备（UDP 广播发现）

- ESP32 透传桥在 UDP 端口 3334 监听发现探测；主机发送 7 字节 `RMF407?`，桥以单播回复 `RMF407!` + 本机 IPv4 4 字节 + TCP 端口 2 字节（端口为大端/网络序）。发现包不进入透传通道，也不改动 STM32 帧。
- 上位机「查找」按钮的完整顺序为：先 UDP 广播发现 → 广播无应答再扫描本网段 → 仍找不到则使用配置中上次的地址。广播同时发往有限广播 `255.255.255.255` 与每块网卡的真实定向广播地址，应答单播回收，因此不依赖掩码。
- 不依赖 mDNS：实测手机热点不转发组播（组播 mDNS 查询 0 应答），本机 Windows 也没有 `.local` 解析器，`rm-f407-bridge.local` 无法解析；桥侧 mDNS 仍保留但只作可选。
- 实测广播发现约 0.6 秒命中。需要主机与桥处于同一二层广播域且 AP 未开启客户端隔离；访客网络会挡住发现。
- 实现位置：上位机 `device_finder.py`；桥工程 `<external-esp32-project>`。
