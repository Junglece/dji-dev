#include "control_tick.h"

#include <string.h>

#include "bb_system.h"
#include "timebase.h"

#include "FreeRTOS.h"
#include "task.h"

#include "stm32f4xx_hal.h"
#include "tim.h"

/* 节拍来自 TIM7（Prescaler 89 + ARR 999，挂 APB1 定时器 90 MHz，见 board/board_clock.h）。
 * NVIC 抢占值 5 由 HAL_TIM_Base_MspInit 配置（ADR-005）。 */

static TaskHandle_t               s_control_task;
static volatile uint32_t          s_start_requested;
static volatile uint32_t          s_started;
static volatile uint32_t          s_tick_timestamp_us;   /* ISR 写、任务读 */
static volatile ControlTickDiag_t s_diag;

/* 控制阶段（本工程这一拍要跑什么）与上一拍的节拍时间戳。都只在任务上下文读写：
 * s_stage 在 TIM7 启动前由 ControlTick_Start 写入，此后只读。 */
static ControlTickStage_t         s_stage;
static uint32_t                   s_last_tick_us;
static uint8_t                    s_last_tick_valid;

void ControlTick_Start(ControlTickStage_t stage)
{
    TaskHandle_t task;
    uint32_t     should_notify;

    taskENTER_CRITICAL();
    should_notify = (s_started == 0u) ? 1u : 0u;
    if (should_notify != 0u)
    {
        s_stage           = stage;   /* 与 START 同一临界区：任务看到"已启动"时控制阶段一定已就位 */
        s_start_requested = 1u;
    }
    task = s_control_task;
    taskEXIT_CRITICAL();

    /* 若任务已绑定，通知会保留到它开始等待；若尚未绑定，任务会看到
     * s_start_requested 并直接越过等待。两种启动顺序都不会丢 START。 */
    if ((task != 0) && (should_notify != 0u))
    {
        xTaskNotifyGive(task);
    }
}

void ControlTick_NotifyFromISR(void)
{
    BaseType_t woken = pdFALSE;

    s_tick_timestamp_us = Timebase_NowUs();
    s_diag.tick_notifications += 1u;      /* 本字段只有 ISR 写 */

    if (s_control_task != 0)
    {
        (void)vTaskNotifyGiveFromISR(s_control_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void ControlTickTask(void *argument)
{
    (void)argument;

    /* 自己取句柄，不依赖创建方的句柄变量名。任务创建后先等待显式 START，
     * SystemService 确认依赖已经准备好后才放行，TIM7 仍然是最后启动项。 */
    taskENTER_CRITICAL();
    s_control_task = xTaskGetCurrentTaskHandle();
    if (s_start_requested == 0u)
    {
        taskEXIT_CRITICAL();
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        taskENTER_CRITICAL();
    }
    s_started = 1u;
    taskEXIT_CRITICAL();

    /* 清掉可能与"任务观察到请求"同时到达的冗余 START 通知；此时 TIM7 尚未启动，
     * 因此不会误清真实节拍。 */
    (void)ulTaskNotifyTake(pdTRUE, 0u);
    (void)HAL_TIM_Base_Start_IT(&htim7);

    for (;;)
    {
        SystemLifecycleSnapshot_t snapshot;
        uint32_t                  count;
        uint32_t                  start_us;
        uint32_t                  exec_us;

        count = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (count > 1u)
        {
            /* 通知被合并：只补记漏周期，绝不连续补跑过期周期（ADR-005）。 */
            s_diag.missed_periods += (count - 1u);
        }
        s_diag.periods_run += 1u;

        start_us = Timebase_NowUs();
        s_diag.last_release_latency_us = Timebase_ElapsedUs(s_tick_timestamp_us, start_us);
        if (s_diag.last_release_latency_us > s_diag.max_release_latency_us)
        {
            s_diag.max_release_latency_us = s_diag.last_release_latency_us;
        }

        /* 控制拍的第一件事：读外部快照，给黑板的读路径一个永久消费者。 */
        if (SystemLifecycleBB_ReadLatest(&snapshot))
        {
            s_diag.read_ok += 1u;
            /* 回绕安全的新旧判断：自上次序号起"前进不超过 2^31"视为前进。
             * 序号是 32 位且允许自然回绕（数据字典 §1.3），不得用普通大小比较。 */
            if ((int32_t)(snapshot.meta.sequence - s_diag.last_sequence) < 0)
            {
                s_diag.sequence_regressions += 1u;   /* 应恒为 0 */
            }
            s_diag.last_sequence = snapshot.meta.sequence;
            s_diag.last_phase    = (uint32_t)snapshot.data.phase;
        }
        else
        {
            s_diag.read_fail += 1u;
        }
        s_diag.guard_retries = SystemLifecycleBB_GetReadRetries();

        /* 实测控制周期：本拍与上一拍的**节拍时间戳**之差（不是任务开始时刻之差，
         * 后者会把释放延迟的抖动算进周期）。第一拍没有上一拍，dt 记 0。 */
        {
            uint32_t tick_ts = s_tick_timestamp_us;   /* ISR 可能随时更新：一次取走 */
            uint32_t dt_us   = 0u;

            if (s_last_tick_valid != 0u)
            {
                dt_us = Timebase_ElapsedUs(s_last_tick_us, tick_ts);
            }
            s_last_tick_us    = tick_ts;
            s_last_tick_valid = 1u;
            s_diag.last_dt_us = dt_us;
            if (dt_us > s_diag.max_dt_us)
            {
                s_diag.max_dt_us = dt_us;
            }

            /* 控制阶段：快照已在上面取到，顺序与任务表的"外部快照 -> 控制器"一致。
             * dt 是量出来的，控制器源码里没有"1ms"这种常数。 */
            if (s_stage != 0)
            {
                s_stage(start_us, dt_us);
            }
        }

        if ((s_diag.periods_run % 1000u) == 0u)
        {
            s_diag.stack_free_words = (uint32_t)uxTaskGetStackHighWaterMark(0);
        }
        exec_us = Timebase_ElapsedUs(start_us, Timebase_NowUs());
        s_diag.last_exec_us = exec_us;
        if (exec_us > s_diag.max_exec_us)
        {
            s_diag.max_exec_us = exec_us;
        }
    }
}

void ControlTick_GetDiagnostics(ControlTickDiag_t *out)
{
    if (out != 0)
    {
        taskENTER_CRITICAL();
        (void)memcpy(out, (const void *)&s_diag, sizeof(*out));
        taskEXIT_CRITICAL();
    }
}
