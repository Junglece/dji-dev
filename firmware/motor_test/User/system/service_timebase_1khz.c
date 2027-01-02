/* TIM7通知、实测dt与时序诊断；不含APP业务。 */
#include "service_timebase_1khz.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "task.h"
#include "board_system.h"
#include <string.h>

static TaskHandle_t s_control_task;
static volatile uint32_t s_tick_timestamp_us;
volatile ServiceTimebase1kHzDiag_t g_control_timing_diag;
static uint32_t s_last_tick_us;
static uint8_t s_last_tick_valid;

/* 控制任务入口绑定通知目标并启动TIM7；失败有诊断，不执行控制。 */
int ServiceTimebase1kHz_Start(void)
{
    if (s_control_task != 0)
        return 0;
    s_control_task = xTaskGetCurrentTaskHandle();
    if (!BoardSystem_StartControlTimer())
    {
        ++g_control_timing_diag.start_failures;
        return 0;
    }
    return 1;
}

/* TIM7只记最新节拍时间并通知固定控制任务，不运行算法。 */
void ServiceTimebase1kHz_NotifyFromISR(void)
{
    BaseType_t woken = pdFALSE;
    s_tick_timestamp_us = SystemTimebase_NowUs();
    ++g_control_timing_diag.tick_notifications;
    if (s_control_task != 0)
    {
        vTaskNotifyGiveFromISR(s_control_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* 等待最新节拍并测量dt；参数为控制任务的有效局部变量地址。 */
void ServiceTimebase1kHz_Wait(uint32_t *now_us, uint32_t *dt_us)
{
    uint32_t count;
    uint32_t tick_us;
    /* 先等待并领取一拍；其余通知与最新时间戳一起取，合并期间到来的节拍。
     * 临界区内只做零等待读取，不能在屏蔽TIM7时阻塞等下一拍。 */
    (void)ulTaskNotifyTake(pdFALSE, portMAX_DELAY);
    taskENTER_CRITICAL();
    count = 1u + ulTaskNotifyTake(pdTRUE, 0u);
    tick_us = s_tick_timestamp_us;
    taskEXIT_CRITICAL();

    if (count > 1u)
        g_control_timing_diag.missed_periods += count - 1u;
    ++g_control_timing_diag.periods_run;
    *now_us = SystemTimebase_NowUs();
    *dt_us = s_last_tick_valid ? tick_us - s_last_tick_us : 0u;
    s_last_tick_us = tick_us;
    s_last_tick_valid = 1u;
    g_control_timing_diag.last_dt_us = *dt_us;
    if (*dt_us > g_control_timing_diag.max_dt_us)
        g_control_timing_diag.max_dt_us = *dt_us;
    g_control_timing_diag.last_release_latency_us = *now_us - tick_us;
    if (g_control_timing_diag.last_release_latency_us > g_control_timing_diag.max_release_latency_us)
        g_control_timing_diag.max_release_latency_us = g_control_timing_diag.last_release_latency_us;
}

/* 一拍业务执行后只记录耗时，不在控制路径扫描任务栈。 */
void ServiceTimebase1kHz_EndPeriod(uint32_t started_us)
{
    uint32_t exec_us = SystemTimebase_NowUs() - started_us;
    g_control_timing_diag.last_exec_us = exec_us;
    if (exec_us > g_control_timing_diag.max_exec_us)
        g_control_timing_diag.max_exec_us = exec_us;
}

/* 任务上下文复制时序诊断；栈扫描在临界区外按需执行。 */
void ServiceTimebase1kHz_GetDiagnostics(ServiceTimebase1kHzDiag_t *out)
{
    if (out != 0)
    {
        taskENTER_CRITICAL();
        memcpy(out, (const void *)&g_control_timing_diag, sizeof(*out));
        taskEXIT_CRITICAL();
        out->stack_free_words = s_control_task ? (uint32_t)uxTaskGetStackHighWaterMark(s_control_task) : 0u;
    }
}
