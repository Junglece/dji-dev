#include "timebase.h"

#include "tim.h"   /* htim2：参数由 MX_TIM2_Init() 配置（见 board/board_clock.h） */

#include "stm32f4xx_hal.h"

/* 64 位时间轴的进位状态。它们必须与 TIM2->CNT 组成一份一致快照；
 * “每个 32 位访问各自原子”并不足以保证跨回绕时三者不会被任务切换拆开。 */
static volatile uint32_t s_high;
static volatile uint32_t s_last_us;

static uint32_t Timebase_LockIrq(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    __DMB();
    return primask;
}

static void Timebase_UnlockIrq(uint32_t primask)
{
    __DMB();
    if ((primask & 1u) == 0u)
    {
        __enable_irq();
    }
}

/* 调用者已经关中断。更新回绕状态并返回与本次 now 对应的完整时间。 */
static uint64_t Timebase_ExtendLocked(uint32_t now)
{
    if (now < s_last_us)
    {
        s_high += 1u;
    }
    s_last_us = now;
    return ((uint64_t)s_high << 32) | (uint64_t)now;
}

void Timebase_Init(void)
{
    (void)HAL_TIM_Base_Start(&htim2);   /* 只启动计数器，不开中断、不做任何分频 */

    s_high    = 0u;
    s_last_us = Timebase_NowUs();
}

uint32_t Timebase_NowUs(void)
{
    return (uint32_t)__HAL_TIM_GET_COUNTER(&htim2);   /* 单次 32 位读取，天然原子 */
}

uint32_t Timebase_ElapsedUs(uint32_t from_us, uint32_t to_us)
{
    return to_us - from_us;   /* 无符号减法：回绕由模运算自然处理 */
}

uint32_t Timebase_NowMs(void)
{
    /* 先扩展再换算，因此低 32 位毫秒约 49.7 天才自然回绕；调用方使用
     * uint32_t 无符号差值即可正确处理该回绕。 */
    return (uint32_t)(Timebase_NowUs64() / 1000u);
}

void Timebase_Extend(void)
{
    uint32_t primask = Timebase_LockIrq();
    uint32_t now     = Timebase_NowUs();

    (void)Timebase_ExtendLocked(now);
    Timebase_UnlockIrq(primask);
}

uint64_t Timebase_NowUs64(void)
{
    uint32_t primask = Timebase_LockIrq();
    uint32_t now     = Timebase_NowUs();
    uint64_t result  = Timebase_ExtendLocked(now);

    Timebase_UnlockIrq(primask);
    return result;
}
