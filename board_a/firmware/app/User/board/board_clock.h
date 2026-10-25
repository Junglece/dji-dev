#ifndef APP_USER_BOARD_BOARD_CLOCK_H
#define APP_USER_BOARD_BOARD_CLOCK_H

/* 板级时钟与「时间来源」契约（A 板 / STM32F427IIH6 / 180 MHz）
 *
 * 本文件只有注释，不定义符号、也不被任何 .c 包含。它存在的唯一目的，是让
 * 「时间从哪来」在 board 层有一个可以照着核对的唯一落点：所有 dt、超时、控制
 * 周期和波特率都由本表推导；换板或改时钟时，本表、CubeMX 的 RCC/TIM 配置与
 * .ioc 必须一起改，不许只改一处。
 *
 * 核对基线（2026-09-19，逐项从 A 板源码读出）：
 *   firmware/app/RM_BoardA_App.ioc        RCC.HSE_VALUE / PLLM / PLLN / APBxCLKDivider
 *   firmware/app/Core/Src/main.c          SystemClock_Config()
 *   firmware/app/Core/Src/tim.c           TIM2 / TIM7 的 Prescaler 与 Period
 *   firmware/app/Core/Src/can.c usart.c dma.c gpio.c  各中断抢占优先级
 *   firmware/app/Core/Inc/stm32f4xx_hal_conf.h        TICK_INT_PRIORITY
 *   firmware/app/Core/Inc/FreeRTOSConfig.h            configPRIO_BITS / 优先级上限
 *   docs/architecture/RM_BoardA_移植基线与硬件事实_v0.1.md §2  180 MHz 重算过程
 *
 * ---------------------------------------------------------------------------
 * 一、时钟链（HSE 12 MHz -> 180 MHz）
 *
 *   HSE              板载晶振                    12 MHz
 *   VCO 输入         HSE / PLLM(6)                2 MHz
 *   VCO 输出         × PLLN(180)                360 MHz
 *   SYSCLK           / PLLP(2)                  180 MHz
 *   AHB / HCLK       SYSCLK / DIV1              180 MHz
 *   APB1 / PCLK1     HCLK / DIV4                 45 MHz   （45 是 F427 的 APB1 上限）
 *   APB1 定时器      PCLK1 × 2                   90 MHz
 *   APB2 / PCLK2     HCLK / DIV2                 90 MHz
 *   APB2 定时器      PCLK2 × 2                  180 MHz
 *   PLLQ             360 / 4                     90 MHz   （不用 USB/SDIO，只需合法）
 *   Flash 等待       FLASH_LATENCY_5              5 WS
 *   VOS              Scale 1（180 MHz 必须）
 *
 * 注意 HSE 是 12 MHz：PLLM=6 让 VCO 输入落在 2 MHz 上限，PLLN=180 得 360 MHz VCO，
 * PLLP=2 得 180 MHz。改晶振值必须重算 PLLM/PLLN/PLLP，不能只改 HSE_VALUE。
 * 与 C 板的差别：C 板是 168 MHz / APB1 42 / APB2 84，本仓库全部时序常数按 180 MHz
 * 重算过；差异与推导见移植基线文档 §2。
 *
 * ---------------------------------------------------------------------------
 * 二、时间来源分工（ADR-005：关键硬件节拍 / 系统时基 / 普通周期调度分离）
 *
 *   SysTick   HCLK 180MHz /1000            1 kHz  FreeRTOS 节拍：调度、延时、超时
 *   TIM6      APB1定时器 90MHz /(89+1)     1 kHz  HAL 时基：HAL_IncTick，喂 HAL_GetTick
 *   TIM7      APB1定时器 90MHz /(89+1)     1 kHz  控制节拍：ISR 只发任务通知，不跑算法
 *   TIM2      APB1定时器 90MHz /(89+1)     1 MHz  32 位自由运行：微秒时间戳与真实 dt
 *
 * TIM6 只是 HAL_GetTick() 的来源，改它会影响 HAL 自身的超时。APP 心跳灯、按键计时
 * 与 Blackboard 时间戳统一使用 TIM2 派生的 Timebase，不依赖 HAL_GetTick()。
 * TIM2 的中断未使能——时间戳只读计数器，不需要中断。
 *
 * ---------------------------------------------------------------------------
 * 三、中断抢占优先级（ADR-005；调用 FromISR 的中断必须落在 5..15）
 *
 *   TIM7 global                 5   能用 RTOS API 的最高档，控制释放必须最快
 *   MPU6600 DRDY (EXTI9_5/PB8)  6   迟了会漏样本（A 板只有一个数据就绪脚）
 *   CAN1/CAN2 RX0               6   迟了会丢帧
 *   CAN1/CAN2 TX、SCE           7   只是「邮箱空了」/错误登记，晚一点无实害
 *   UART7/USART3/USART6         7   只登记进度并唤醒任务
 *   DMA 各接收流                7   同上
 *   TIM6 (TIM6_DAC)            15   HAL 时基：纯软件计数、不调 RTOS API
 *   SysTick                    15   FreeRTOS 内核节拍
 *   EXTI2（按键 PB2）           15   消抖在任务里做，不属实时链
 *
 * 分组为 4 位全抢占、无子优先级：
 *   HAL_Init() -> HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4)
 *   configPRIO_BITS=4、configLIBRARY_LOWEST_INTERRUPT_PRIORITY=15、
 *   configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5、TICK_INT_PRIORITY=15。
 *
 * ---------------------------------------------------------------------------
 * 四、外设挂载速查（算波特率与 SPI 分频时要用）
 *
 *   APB2 = 90 MHz : SPI5(MPU6600)、USART6(视觉)
 *   APB1 = 45 MHz : **UART7(J42 USER串口：主机链路+Bootloader 升级口)**、USART3、CAN1(PD0/PD1，电调专用)、CAN2
 *                    （USART1=PB6/PB7 是 DBUS 口，本工程暂未使用）
 *
 *   CAN 1 Mbit/s：APB1 45 MHz -> 45 tq/bit；Prescaler=5 -> 9 tq（111.1 ns × 9 = 1 µs），
 *     BS1=7TQ、BS2=1TQ、SJW=1TQ，采样点 88.9%（C 板 78.6%）。两路同一组参数。
 *   SPI5：90 MHz / 32 = 2.8125 MHz；MPU6600 的 SPI 上限待上板确认（见器件层头文件
 *     User/device/imu/mpu6600.h 的「未上板确认项」）。
 *   USART 速率：USART6 在 90 MHz；UART7/USART3 在 45 MHz。
 *     115200：45e6/(16*115200)=24.4 -> BRR 24+7/16，实际 115018（+0.07%）。
 *     921600：45e6/(16*921600)=3.05 -> BRR 3+1/16，实际 918367（-0.35%），远小于
 *       16 倍过采样约 ±2% 的可用容差，可用；两套固件的 UART7 都在这一档。
 */

#endif /* APP_USER_BOARD_BOARD_CLOCK_H */
