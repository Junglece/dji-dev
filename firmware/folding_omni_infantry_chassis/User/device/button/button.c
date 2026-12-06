/* 逻辑按键的消抖与事件识别，不包含板级引脚、HAL或升级逻辑。 */
#include "button.h"

/* 上电按住也先经过消抖，再从稳定按下时刻计算长按。 */
void Button_Init(Button_t *button, const ButtonConfig_t *config, uint32_t now_ms)
{
    button->config = *config;
    button->candidate = (uint8_t)BoardGpio_ReadActive(config->input);
    button->candidate_since_ms = now_ms;
    button->stable_down = 0u;
    button->pressed_since_ms = now_ms;
    button->long_reported = 0u;
}

/* 当前电平稳定足够时间后再确认变化；无符号时间差支持毫秒回绕。 */
ButtonEvent_e Button_Scan(Button_t *button, uint32_t now_ms)
{
    uint8_t raw = (uint8_t)BoardGpio_ReadActive(button->config.input);
    if (raw != button->candidate)
    {
        button->candidate = raw;
        button->candidate_since_ms = now_ms;
        return BUTTON_EVENT_NONE;
    }
    if ((uint32_t)(now_ms - button->candidate_since_ms) < button->config.debounce_ms)
        return BUTTON_EVENT_NONE;

    if (button->candidate != button->stable_down)
    {
        button->stable_down = button->candidate;
        if (button->stable_down)
        {
            button->pressed_since_ms = now_ms;
            button->long_reported = 0u;
            return BUTTON_EVENT_NONE;
        }
        return button->long_reported ? BUTTON_EVENT_NONE : BUTTON_EVENT_SHORT;
    }
    if (button->stable_down && !button->long_reported &&
        (uint32_t)(now_ms - button->pressed_since_ms) >= button->config.long_press_ms)
    {
        button->long_reported = 1u;
        return BUTTON_EVENT_LONG;
    }
    return BUTTON_EVENT_NONE;
}
