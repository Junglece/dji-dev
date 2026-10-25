#ifndef SHARED_BOARD_PINS_H
#define SHARED_BOARD_PINS_H

/* 板级引脚常量（APP 与 Bootloader 共用，纯数字定义，不含 HAL 类型）
 *
 * 重要：下列常量是"位掩码"，等价于 HAL 的 GPIO_PIN_x，不是引脚序号。
 *       必须取 1u<<n 的数值（如 PF14 = 0x4000）。若误写成引脚序号（如 14），
 *       HAL_GPIO_WritePin/TogglePin 会静默操作到错误的引脚上，且因为两者同为
 *       uint16_t，编译器既不报错也不告警。
 *
 * A 板（本文件当前的目标板）事实：
 *   LED 绿 : PF14 = 1u<<14 = 0x4000，端口 GPIOF
 *   LED 红 : PE11 = 1u<<11 = 0x0800，端口 GPIOE
 *   蓝灯   : **A 板没有蓝灯**，BOARD_LED_PIN_B 定义为 0，使用方必须先判非 0
 *   按键   : PB2  = 1u<<2  = 0x0004，端口 GPIOB，按下为低电平
 *
 * 与 C 板的架构差异（必须知道，否则会静默点错灯）：
 *   C 板三色灯在**同一个** GPIOH 上（R=PH12/G=PH11/B=PH10），所以各 board 文件只写
 *   一个端口常量 GPIOH 就够；A 板的两颗灯在**两个不同端口**（绿 GPIOF / 红 GPIOE），
 *   因此"端口归属"必须由各 board 文件自己写（app_led.c 用 GPIOF、system_fault.c 用
 *   GPIOE），本文件只固定"引脚掩码 + 有效电平"。
 *   两颗灯各自独立驱动，可以同时亮（愿意的话红绿同亮是合法的，不需要互斥）。
 *
 * 有效电平 BOARD_LED_ACTIVE_HIGH：C 板是 1（已上板逐个点亮确认）。A 板的两颗灯
 *   都是三极管驱动，按原理图应为高电平点亮，但**尚未上板确认**：APP 第一次上电的
 *   启动灯型（双闪-停顿）就是它的验证用例；若上电后"该亮时灭、该灭时亮"，把这里改成 0。
 *
 * 按键：C 板 PA0 靠板载外部上拉（引脚 NOPULL，按下为低）；A 板 PB2 **没有**外部电阻，
 *   靠 MCU 内部下拉（.ioc: GPIO_PULLDOWN），按下为高。见下面的 BOARD_KEY_ACTIVE_HIGH。
 */

#define BOARD_LED_PIN_R        0x0800u   /* PE11 = 1u<<11 */
#define BOARD_LED_PIN_G        0x4000u   /* PF14 = 1u<<14 */
#define BOARD_LED_PIN_B        0x0000u   /* A 板没有蓝灯：0 表示"不存在"，用前先判非 0 */
#define BOARD_LED_ACTIVE_HIGH  0u        /* 1=SET 点亮；0=RESET 点亮 */
/* 上面这条来自原理图第 3 页：VCC_3V3_S -> D9/D10(LED) -> R15/R16(1K) -> MCU 引脚，
 * 即引脚拉低才有电流，所以是**低电平点亮**（与 C 板相反，C 板是高电平点亮）。
 * 上电启动灯型可直接复核：若该亮时灭、该灭时亮，说明这里或硬件与推断不符。 */

#define BOARD_KEY_PIN          0x0004u   /* PB2 = 1u<<2 */
/* 按键极性（原理图第 5 页：VCC_3V3_S -> 用户按键 S1 -> PB2，**没有**外部上/下拉）：
 * 按下 = 高电平，松开 = 悬空 -> 必须靠 MCU 内部下拉，所以 .ioc 里 PB2 配的是
 * GPIO_PULLDOWN，本常量是 1（与 C 板 PA0 的"外部上拉+按下为低"相反）。 */
#define BOARD_KEY_ACTIVE_HIGH  1u

#endif /* SHARED_BOARD_PINS_H */
