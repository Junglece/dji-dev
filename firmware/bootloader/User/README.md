# firmware/bootloader/User —— Bootloader 自定义代码

首次烧录、升级救援、消息时序及开发边界见[Bootloader详细说明](../README.md)；共同写法见[代码规范](../../../docs/development/coding_conventions.md)。本文件仅作目录速查。

Bootloader 是独立固件工程：向量表 0x08000000、Flash 48KB，只负责启动判断与 OTA，不依赖 APP 业务代码。

## 目录分层

| 目录 | 职责 |
|---|---|
| board/ | 板级资源：LED（PH10/PH11/PH12）、按键（PA0）、Flash 端口（扇区几何/擦写/读回/CRC） |
| boot/ | 启动逻辑：进入原因判定、镜像可信度检查、升级等待、清理与跳转 |
| service/ | `upgrade_uart_port.c` 只搬运 USART1 字节；`upgrade_session.c` 只解析协议并推进阶段；`image_store.c` 统一负责擦除、逐块写入、重发比对与原子提交 |

## 规则

- 与 APP 共享的契约只放在 `shared/`（Boot Request、APP 布局、CRC）；Bootloader 不依赖 APP 的任何代码；
- 不使用 FreeRTOS；不注册 CAN/SPI/USART3/USART6 等业务外设；
- 只允许生成文件在 `/* USER CODE BEGIN/END */` 桥接内调用本目录入口；
- 不保留仅供开发期使用的自检代码：模块正确性由真实路径（上电 / 串口升级）验证。

## 升级数据流

```text
USART1 IRQ
    -> upgrade_uart_port（字节缓冲；ISR 不碰解析器）
    -> upgrade_session（帧解析、状态迁移、响应与错误映射）
    -> image_store（APP 区擦写、CRC/向量复核、初始 SP 最后提交）
```

升级阶段与 Bootloader 七状态是两层信息：前者描述 OTA 会话进度，后者负责整个
Bootloader 的启动决策和 LED。两者只在 `boot_state.c` 的一个映射函数中相遇，不交叉持有。
