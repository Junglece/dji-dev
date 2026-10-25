#include "app_tasks.h"

#include "attitude_service.h"
#include "can_service.h"
#include "control_tick.h"
#include "esc_service.h"
#include "host_link.h"
#include "imu_service.h"
#include "motor_service.h"
#include "system_service.h"

#include "FreeRTOS.h"
#include "task.h"

/* 栈大小单位是 StackType_t word，Cortex-M4 每 word 4 字节。 */
#define APP_SYSTEM_STACK_WORDS   512u
#define APP_CONTROL_STACK_WORDS 1024u

static StaticTask_t s_system_tcb;
static StackType_t  s_system_stack[APP_SYSTEM_STACK_WORDS];
static StaticTask_t s_control_tcb;
static StackType_t  s_control_stack[APP_CONTROL_STACK_WORDS];
static TaskHandle_t s_system_task;
static TaskHandle_t s_control_task;

/* 本工程的一拍：跑当前执行器的控制步伐。
 * 8 路 PWM 电调接入后，这里再加 EscService 的周期步伐（顺序：控制 -> 输出）。 */
static void AppTasks_ControlStep(uint32_t now_us, uint32_t dt_us)
{
    MotorService_ControlStep(now_us, dt_us);   /* CAN 电机台架（现有） */
    EscService_Step(now_us);                   /* 8 路 PWM 电调：写 CCR + 1 kHz 回传 */
}

int AppTasks_CreateAll(void)
{
    if ((s_system_task != 0) || (s_control_task != 0))
    {
        return 0;
    }

    /* 创建时调度器尚未启动，这里只建任务对象。
     * 真正的 CAN 端口武装、UART DMA、SPI/EXTI 初始化留在各任务入口，
     * 因为那些初始化必须在任务上下文、且不能早于内核对 FromISR API 的放行。 */
    EscService_Init();   /* 电调目标先落在零油门，再建任务 */

    if ((CanService_CreateTasks() == 0) ||
        (HostLink_CreateTasks() == 0) ||
        (ImuService_CreateTask() == 0) ||
        (AttitudeService_CreateTask() == 0))
    {
        return 0;
    }

    s_control_task = xTaskCreateStatic(ControlTickTask, "ControlTick",
                                       APP_CONTROL_STACK_WORDS, 0,
                                       tskIDLE_PRIORITY + 6u,
                                       s_control_stack, &s_control_tcb);
    s_system_task = xTaskCreateStatic(SystemServiceTask, "SystemService",
                                      APP_SYSTEM_STACK_WORDS, 0,
                                      tskIDLE_PRIORITY + 2u,
                                      s_system_stack, &s_system_tcb);
    return ((s_control_task != 0) && (s_system_task != 0)) ? 1 : 0;
}

void AppTasks_StartControlTick(void)
{
    ControlTick_Start(AppTasks_ControlStep);
}
