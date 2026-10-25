#include "esc_pwm_out.h"

#include "main.h"
#include "tim.h"

/* 通道 -> (定时器, 通道宏)。索引顺序即协议顺序 ch1..ch8。 */
static TIM_HandleTypeDef *const s_timer[ESC_PWM_OUT_CHANNELS] =
{
    &htim4, &htim4, &htim4, &htim4,
    &htim5, &htim5, &htim5, &htim5
};

static const uint32_t s_channel[ESC_PWM_OUT_CHANNELS] =
{
    TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4,
    TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
};

static uint8_t s_started;

void EscPwmOut_SetPulseUs(uint8_t channel, uint16_t pulse_us)
{
    if (channel >= ESC_PWM_OUT_CHANNELS)
    {
        return;
    }
    __HAL_TIM_SET_COMPARE(s_timer[channel], s_channel[channel], (uint32_t)pulse_us);
}

uint16_t EscPwmOut_GetPulseUs(uint8_t channel)
{
    if (channel >= ESC_PWM_OUT_CHANNELS)
    {
        return 0u;
    }
    return (uint16_t)__HAL_TIM_GET_COMPARE(s_timer[channel], s_channel[channel]);
}

void EscPwmOut_SetAllPulseUs(uint16_t pulse_us)
{
    uint8_t index;

    for (index = 0u; index < ESC_PWM_OUT_CHANNELS; ++index)
    {
        EscPwmOut_SetPulseUs(index, pulse_us);
    }
}

void EscPwmOut_Init(void)
{
    uint8_t index;

    /* 先写安全脉宽再启动：CubeMX 生成的初始 Pulse=0，直接启动会让电调先看到一段 0 µs。 */
    EscPwmOut_SetAllPulseUs(ESC_PWM_OUT_SAFE_US);

    if (s_started != 0u)
    {
        return;
    }
    for (index = 0u; index < ESC_PWM_OUT_CHANNELS; ++index)
    {
        (void)HAL_TIM_PWM_Start(s_timer[index], s_channel[index]);
    }
    s_started = 1u;
}
