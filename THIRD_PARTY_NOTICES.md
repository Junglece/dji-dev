# 第三方组件与许可状态

本文件列出仓库内可见声明，方便公开前逐项核对；不替代各组件原始许可证，也不为自有代码选择许可证。

| 组件 | 所在位置 | 原始声明入口 |
|---|---|---|
| STM32F4 HAL | firmware/*/Drivers/STM32F4xx_HAL_Driver | LICENSE.txt及各源文件头 |
| CMSIS Core及相关组件 | firmware/*/Drivers/CMSIS | LICENSE.txt及每个组件/文件自己的SPDX或版权 |
| STM32F4 CMSIS Device | firmware/*/Drivers/CMSIS/Device/ST/STM32F4xx | LICENSE.txt及源文件头 |
| CMSIS DSP附带ComputeLibrary | firmware/*/Drivers/CMSIS/DSP/ComputeLibrary | LICENSE.txt；不是已接入业务的算法依赖 |
| FreeRTOS Kernel V10.3.1 | 三个APP的Middlewares/Third_Party/FreeRTOS/Source | LICENSE及tasks.c等文件头 |
| CubeMX/Keil生成文件 | firmware/*/Core、启动文件及工程配置 | 文件头和对应组件声明 |

FreeRTOS源码包含MIT授权文本；CMSIS Core文件包含Apache-2.0标识；ST组件的LICENSE.txt说明其包条款及缺少包条款时的后备许可。不能把整棵Drivers统一当成自有代码或一种许可证。
上游版权、许可全文及免责声明保留不改。自维护注释清理不覆盖第三方头部和CubeMX USER CODE标记。

自有User/shared/tools/tests及文档尚未由项目所有者选择统一开源许可证，因此没有新增顶层LICENSE或擅自添加MIT/Apache标识。
正式公开前，由所有者确认自有代码来源与许可选择、第三方组件各自要求，以及是否需要补充相关包条款/NOTICE。不要用本文件代替该确认。
旧工程、外部IMU方案、上位机和ESP固件不因为被文档引用而自动包含在本仓库或获得授权；没有随库提供的外部工程不是编译必需品。
