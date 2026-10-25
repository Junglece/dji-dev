#include "button.h"

#include "board_pins.h"

#include "stm32f4xx_hal.h"

#define BUTTON_PORT        GPIOB          /* 见 shared/board_pins.h：A 板按键在 GPIOB（PB2） */
#define BUTTON_PIN         BOARD_KEY_PIN
#if (BOARD_KEY_ACTIVE_HIGH != 0u)
#define BUTTON_ACTIVE_LOW  0u             /* A 板：按下为高（VCC_3V3_S->开关->PB2，内部下拉） */
#else
#define BUTTON_ACTIVE_LOW  1u
#endif

typedef struct
{
    uint8_t  stable_down;      /* 已消抖的稳定电平 */
    uint8_t  candidate;        /* 正在观察的原始电平 */
    uint32_t candidate_since;  /* 当前候选电平从什么时候开始 */
    uint32_t pressed_since;    /* 稳定按下从什么时候开始 */
    uint8_t  long_reported;    /* 本次按住是否已经报过长按 */
} ButtonState_t;

static ButtonState_t s_button;

static uint8_t Button_ReadRaw(void)
{
#if (BUTTON_ACTIVE_LOW != 0u)
    return (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_RESET) ? 1u : 0u;
#else
    return (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_SET) ? 1u : 0u;
#endif
}

void Button_Init(uint32_t now_ms)
{
    s_button.candidate       = Button_ReadRaw();
    s_button.candidate_since = now_ms;
    s_button.stable_down     = 0u;      /* 初值取"未按下"，按下要点亮一次消抖窗口 */
    s_button.pressed_since   = now_ms;
    s_button.long_reported   = 0u;
}

ButtonEvent_e Button_Scan(uint32_t now_ms)
{
    uint8_t raw = Button_ReadRaw();

    if (raw != s_button.candidate)
    {
        s_button.candidate       = raw;
        s_button.candidate_since = now_ms;
        return BUTTON_EVENT_NONE;               /* 电平刚变，重新起算消抖窗口 */
    }

    if ((uint32_t)(now_ms - s_button.candidate_since) < BUTTON_DEBOUNCE_MS)
    {
        return BUTTON_EVENT_NONE;               /* 仍在抖动窗口内 */
    }

    if (s_button.candidate != s_button.stable_down)
    {
        s_button.stable_down = s_button.candidate;
        if (s_button.stable_down != 0u)
        {
            s_button.pressed_since = now_ms;
            s_button.long_reported = 0u;
            return BUTTON_EVENT_NONE;
        }
        /* 稳定释放：长按已经报过就不再补一个短按 */
        return (s_button.long_reported == 0u) ? BUTTON_EVENT_SHORT : BUTTON_EVENT_NONE;
    }

    if ((s_button.stable_down != 0u) && (s_button.long_reported == 0u) &&
        ((uint32_t)(now_ms - s_button.pressed_since) >= BUTTON_LONG_MS))
    {
        s_button.long_reported = 1u;
        return BUTTON_EVENT_LONG;
    }

    return BUTTON_EVENT_NONE;
}
