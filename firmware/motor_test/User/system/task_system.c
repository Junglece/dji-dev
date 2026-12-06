/* 10ms系统维护：LED、按键和时间扩展。 */
#include "task_system.h"

#include "system_boot.h"
#include "device/led/led.h"
#include "device/button/button.h"
#include "system_timebase_1mhz.h"

#include "FreeRTOS.h"
#include "task.h"

/* LED、按键与时间轴维护共用 10ms 周期；不处理串口，不创建其他任务。 */
#define APP_SYSTEM_PERIOD_MS 10u

static Button_t s_user_button;
static Led_t s_status_led;
static const ButtonConfig_t s_button_config = {BOARD_GPIO_USER_BUTTON, 30u, 2000u};

/* 绿灯双闪三组后心跳；灯效只说明本任务在推进，不表示业务就绪。 */
static const LedStep_t s_startup_steps[] = {{1u, 100u}, {0u, 100u}, {1u, 100u}, {0u, 700u}};
static const LedPattern_t s_startup_pattern = {s_startup_steps, 4u, 3u};
static const LedStep_t s_heartbeat_steps[] = {{0u, 250u}, {1u, 250u}};
static const LedPattern_t s_heartbeat_pattern = {s_heartbeat_steps, 2u, 0u};

/* 初始化LED/按键；随后每10ms维护指示、按键和时间轴。 */
void System_Task(void *argument)
{
    TickType_t last_wake;
    uint32_t now;

    (void)argument;

    /* 任务均由 main() 创建；这里仅做低频系统工作的运行期初始化。 */
    now = SystemTimebase_NowMs();
    Led_Init(&s_status_led, BOARD_GPIO_LED_GREEN, &s_startup_pattern, now);
    Button_Init(&s_user_button, &s_button_config, now);

    last_wake = xTaskGetTickCount();

    for (;;)
    {
        ButtonEvent_e event;

        now = SystemTimebase_NowMs(); /* 读取时同时维护64位时间轴，约49.7天毫秒回绕 */
        event = Button_Scan(&s_user_button, now);

        if (Led_Tick(&s_status_led, now))
            Led_SetPattern(&s_status_led, &s_heartbeat_pattern, now);

        /* 长按进入 Bootloader；短按未分配业务功能。 */
        if (event == BUTTON_EVENT_LONG)
        {
            SystemBoot_RequestUpgrade(); /* 置安全态 -> 写 Boot Request -> 复位，不返回 */
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_SYSTEM_PERIOD_MS));
    }
}
