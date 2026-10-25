# A板备用源码

本目录保存RoboMaster A型开发板独立APP／Bootloader源码，供恢复或专项开发参考。A板尚未纳入本版本C板的重构和回归范围，不继承C板验证结果。

| 项目 | A板 |
|---|---|
| 芯片 | STM32F427IIH6，2MB Flash |
| Bootloader | firmware/bootloader/MDK-ARM/RM_BoardA_Bootloader.uvprojx |
| APP | firmware/app/MDK-ARM/RM_BoardA_App.uvprojx |
| Flash | BL 0x08000000..0x0800BFFF；APP 0x08020000..0x081FFFFF |
| Boot Request | 0x2002FFE0..0x2002FFFF，32B UNINIT |
| 上位机串口 | UART7 PE7 RX／PE8 TX，921600 8N1，J42 USER接口 |
| 配套上位机 | ../host_tool，选择a_board；不套用C板目录和参数槽位 |

首次使用同样先经SWD下载A板Bootloader，再下载A板APP；HEX自带链接地址，BIN需要正确起点。不能将C板镜像刷入A板，也不能覆盖两者不同的Boot Request区域。具体构建参数以本目录自己的.ioc、Keil项目和链接脚本为准。

这里只保存源码和构建所需内容，原始记录、测试／验证脚本和个人配置不随库提供。第三方许可证保留在各组件目录。
