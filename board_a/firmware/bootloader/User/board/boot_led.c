#include "boot_led.h"

#include "board_pins.h"

#include "stm32f4xx_hal.h"

/* A 板双 LED 分属 GPIOE/PF；引脚掩码与有效电平由 shared/board_pins.h 定义。 */
#define BOOT_LED_PIN_R        BOARD_LED_PIN_R
#define BOOT_LED_PIN_G        BOARD_LED_PIN_G
#define BOOT_LED_ACTIVE_HIGH  BOARD_LED_ACTIVE_HIGH

#define BOOT_LED_SLOW_HALF_MS 500u
#define BOOT_LED_FAST_HALF_MS 100u

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
} BootLedPin_t;

static const BootLedPin_t s_leds[2] =
{
    { GPIOE, BOOT_LED_PIN_R },   /* 0 = 红 PE11 */
    { GPIOF, BOOT_LED_PIN_G }    /* 1 = 绿 PF14 */
};

static BootLedPattern_e s_pattern = BOOT_LED_OFF;
static uint32_t         s_last_toggle_ms = 0u;
static uint8_t          s_on = 0u;

static void BootLed_Write(uint32_t index, uint8_t on)
{
#if (BOOT_LED_ACTIVE_HIGH != 0u)
    GPIO_PinState level = (on != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET;
#else
    GPIO_PinState level = (on != 0u) ? GPIO_PIN_RESET : GPIO_PIN_SET;
#endif
    HAL_GPIO_WritePin(s_leds[index].port, s_leds[index].pin, level);
}

static void BootLed_Apply(void)
{
    switch (s_pattern)
    {
        case BOOT_LED_YELLOW_SLOW:              /* 黄：红 + 绿 一起随半周期翻转 */
            BootLed_Write(0u, s_on);
            BootLed_Write(1u, s_on);
            break;
        case BOOT_LED_GREEN_FAST:
            BootLed_Write(0u, 0u);
            BootLed_Write(1u, s_on);
            break;
        case BOOT_LED_RED_SLOW:                 /* 预留灯型：当前无调用者 */
        case BOOT_LED_RED_FAST:
            BootLed_Write(0u, s_on);
            BootLed_Write(1u, 0u);
            break;
        case BOOT_LED_OFF:
        default:
            BootLed_Write(0u, 0u);
            BootLed_Write(1u, 0u);
            break;
    }
}

void BootLed_Init(void)
{
    s_pattern        = BOOT_LED_OFF;
    s_last_toggle_ms = HAL_GetTick();
    s_on             = 0u;
    BootLed_Apply();
}

void BootLed_SetPattern(BootLedPattern_e pattern)
{
    s_pattern        = pattern;
    s_last_toggle_ms = HAL_GetTick();
    s_on             = (pattern == BOOT_LED_OFF) ? 1u : 0u;
    BootLed_Apply();
}

void BootLed_Tick(uint32_t now_ms)
{
    uint32_t half;

    switch (s_pattern)
    {
        case BOOT_LED_YELLOW_SLOW:
        case BOOT_LED_RED_SLOW:
            half = BOOT_LED_SLOW_HALF_MS;
            break;
        case BOOT_LED_GREEN_FAST:
        case BOOT_LED_RED_FAST:
            half = BOOT_LED_FAST_HALF_MS;
            break;
        default:
            return;   /* OFF / SOLID 为静态 */
    }
    if ((now_ms - s_last_toggle_ms) >= half)
    {
        s_last_toggle_ms = now_ms;
        s_on = (uint8_t)(s_on ^ 1u);
        BootLed_Apply();
    }
}
