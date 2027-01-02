/* 应用阶段及输出许可的私有最新值队列。 */
#include "system_state.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

/* 应用阶段由本模块发布；队列只保存阶段，输出许可在读取时推导，消费者只读副本。 */
static StaticQueue_t s_phase_queue_control;
SystemPhase_e g_system_phase;
static QueueHandle_t s_phase_queue;

/* 初始化APP状态的私有官方队列。 */
int SystemState_Init(void)
{
    SystemPhase_e phase = SYSTEM_PHASE_STARTING;
    if (s_phase_queue != 0) return 0;
    s_phase_queue = xQueueCreateStatic(1u, sizeof(g_system_phase),
                                        (uint8_t *)&g_system_phase, &s_phase_queue_control);
    return s_phase_queue && xQueueOverwrite(s_phase_queue, &phase) == pdPASS;
}

/* 复制最新状态；任何消费者读取都不会清空队列。 */
int SystemState_Get(SystemState_t *out)
{
    if (!s_phase_queue || !out || xQueuePeek(s_phase_queue, &out->phase, 0u) != pdPASS) return 0;
    out->output_enabled = (uint8_t)(out->phase == SYSTEM_PHASE_ACTIVE);
    return 1;
}

/* 启动与维护可能来自不同任务，读改写在同一临界区完成。 */
int SystemState_SetActive(void)
{
    SystemPhase_e phase;
    int accepted = 0;
    taskENTER_CRITICAL();
    if (s_phase_queue && xQueuePeek(s_phase_queue, &phase, 0u) == pdPASS && phase != SYSTEM_PHASE_MAINTENANCE)
    {
        phase = SYSTEM_PHASE_ACTIVE;
        accepted = xQueueOverwrite(s_phase_queue, &phase) == pdPASS;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

/* 单次队列覆盖自带临界区；维护为终态，通信/传感器任务继续运行。 */
void SystemState_BeginMaintenance(void)
{
    SystemPhase_e phase = SYSTEM_PHASE_MAINTENANCE;
    if (s_phase_queue) (void)xQueueOverwrite(s_phase_queue, &phase);
}

/* 应用读取开关后传给执行器；设备库不认识APP阶段。 */
int SystemState_OutputAllowed(void)
{
    SystemState_t state;
    return SystemState_Get(&state) && state.output_enabled != 0u;
}
