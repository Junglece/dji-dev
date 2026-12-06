/* 执行LED灯型和重复次数，灯型选择及业务含义由APP决定。 */
#include "led.h"

/* 绑定硬件能力并开始第一份静态灯型。 */
void Led_Init(Led_t *led, BoardGpioId_e output, const LedPattern_t *pattern, uint32_t now_ms)
{
    led->output = output;
    Led_SetPattern(led, pattern, now_ms);
}

/* 切换灯型时重新起算当前步骤，不保存同义的亮灭缓存。 */
void Led_SetPattern(Led_t *led, const LedPattern_t *pattern, uint32_t now_ms)
{
    led->pattern = pattern;
    led->changed_ms = now_ms;
    led->step = 0u;
    led->completed_repeats = 0u;
    BoardGpio_WriteActive(led->output, pattern->steps[0].on);
}

/* 延迟调用也不补跑历史灯效；结束事件交给调用者选择下一灯型。 */
int Led_Tick(Led_t *led, uint32_t now_ms)
{
    const LedPattern_t *pattern = led->pattern;
    if (pattern == 0 || (uint32_t)(now_ms - led->changed_ms) < pattern->steps[led->step].duration_ms)
        return 0;
    led->changed_ms = now_ms;
    if (++led->step == pattern->step_count)
    {
        led->step = 0u;
        if (pattern->repeats && ++led->completed_repeats == pattern->repeats)
        {
            led->pattern = 0;
            return 1;
        }
    }
    BoardGpio_WriteActive(led->output, pattern->steps[led->step].on);
    return 0;
}
