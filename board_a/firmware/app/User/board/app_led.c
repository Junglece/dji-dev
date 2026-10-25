#include "app_led.h"

#include "board_pins.h"

#include "stm32f4xx_hal.h"

#define APP_LED_PORT   GPIOF              /* 见 shared/board_pins.h：A 板绿灯在 GPIOF（PF14） */
#define APP_LED_PIN    BOARD_LED_PIN_G    /* 心跳/启动灯型都使用绿色 */

#define APP_LED_HEARTBEAT_HALF_MS 250u    /* 运行心跳：均匀 2Hz 翻转 */

/* 启动灯型："双闪-停顿"重复若干组。用来表明 APP 已经跑起来，且与
 * Bootloader 的等待（均匀 1Hz）与心跳（均匀 2Hz）都能一眼分开。 */
typedef struct
{
    uint8_t  on;
    uint16_t ms;
} AppLedStep_t;

static const AppLedStep_t s_startup_steps[] =
{
    { 1u, 100u },
    { 0u, 100u },
    { 1u, 100u },
    { 0u, 700u }
};

#define APP_LED_STARTUP_STEPS  (sizeof(s_startup_steps) / sizeof(s_startup_steps[0]))
#define APP_LED_STARTUP_GROUPS 3u

static uint32_t s_last_ms     = 0u;
static uint8_t  s_on          = 0u;
static uint8_t  s_step        = 0u;
static uint8_t  s_groups_left = 0u;

static void AppLed_Apply(uint8_t on)
{
#if (BOARD_LED_ACTIVE_HIGH != 0u)
    HAL_GPIO_WritePin(APP_LED_PORT, APP_LED_PIN, (on != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    HAL_GPIO_WritePin(APP_LED_PORT, APP_LED_PIN, (on != 0u) ? GPIO_PIN_RESET : GPIO_PIN_SET);
#endif
}

void AppLed_Init(void)
{
    s_last_ms     = HAL_GetTick();
    s_on          = s_startup_steps[0].on;
    s_step        = 0u;
    s_groups_left = APP_LED_STARTUP_GROUPS;
    AppLed_Apply(s_on);
}

void AppLed_Tick(uint32_t now_ms)
{
    uint32_t step_ms = (s_groups_left != 0u) ? s_startup_steps[s_step].ms
                                             : APP_LED_HEARTBEAT_HALF_MS;

    if ((now_ms - s_last_ms) < step_ms)
    {
        return;
    }
    s_last_ms = now_ms;

    if (s_groups_left != 0u)
    {
        s_step++;
        if (s_step >= APP_LED_STARTUP_STEPS)
        {
            s_step = 0u;
            s_groups_left--;
        }
        /* 还有下一组就回到第一步（亮）；启动灯型结束则熄灭，交给心跳翻转 */
        s_on = (s_groups_left != 0u) ? s_startup_steps[s_step].on : 0u;
    }
    else
    {
        s_on = (uint8_t)(s_on ^ 1u);
    }
    AppLed_Apply(s_on);
}
