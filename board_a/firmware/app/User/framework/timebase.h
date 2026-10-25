#ifndef APP_USER_FRAMEWORK_TIMEBASE_H
#define APP_USER_FRAMEWORK_TIMEBASE_H

#include <stdint.h>

/* 单调时间基准：TIM2 以 1 MHz、32 位自由运行计数。
 * 定时器参数（Prescaler 83 / ARR 0xFFFFFFFF / 挂 APB1 定时器 84MHz）见 board/board_clock.h，
 * 由 CubeMX 在 MX_TIM2_Init() 里配置；本模块只负责启动与读取。
 *
 * 为什么不用 HAL_GetTick()：1 ms 粒度对真实 dt、数据年龄、执行时间和释放延迟都太粗。
 * 本模块是全工程的时间来源，HAL_GetTick() 只留给 HAL 内部使用。
 *
 * 特性：
 *   - 32 位 @1MHz，回绕周期约 71.6 分钟。**所有间隔必须用无符号减法**（用 Timebase_ElapsedUs），
 *     这样回绕、跨零点和任意小于一个回绕周期的间隔都正确；
 *   - 只读计数器、不产生中断（TIM2 的 NVIC 未使能），不打扰任何实时链；
 *   - 不依赖 FreeRTOS，可在调度器启动前使用。 */

/* 启动 TIM2；必须在 MX_TIM2_Init() 之后调用一次。 */
void Timebase_Init(void);

/* 当前计数值，单位微秒。回绕后数值自然变小，不要当绝对时间用。 */
uint32_t Timebase_NowUs(void);

/* 从 from_us 到 to_us 经过的微秒数。用无符号减法，所以期间发生一次回绕仍正确；
 * 调用者必须保持参数方向正确，且真实间隔小于一个完整回绕周期。 */
uint32_t Timebase_ElapsedUs(uint32_t from_us, uint32_t to_us);

/* 由64位时间轴派生的低32位毫秒计数，约49.7天自然回绕。
 * 毫秒间隔继续使用uint32_t无符号减法。 */
uint32_t Timebase_NowMs(void);

/* 64 位微秒时间轴：低 32 位就是 TIM2 计数，高 32 位是需要维护的扩展位。
 * 用途：快照元数据这类需要"不回绕的绝对时间"的地方。
 *
 * 约束：**扩展路径必须至少每 71.6 分钟运行一次**（低 32 位回绕周期）；它可以是
 * Timebase_Extend()、Timebase_NowUs64()或Timebase_NowMs()，当前由SystemService
 * 的10ms循环明确承担。Timebase_NowUs64/NowMs本身也会在同一个
 * 极短中断临界区内维护进位，保证高位、上次低位和本次TIM2计数是一致快照。
 * 该临界区只包含一次寄存器读取、比较和两个32位写入，不参与控制算法。 */
void     Timebase_Extend(void);
uint64_t Timebase_NowUs64(void);

#endif /* APP_USER_FRAMEWORK_TIMEBASE_H */
