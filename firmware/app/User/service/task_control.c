/* TIM7释放的控制任务，执行顺序在本文件显式列出。 */
#include "task_control.h"
#include "system_state.h"
#include "host_debug.h"
#include "service_timebase_1khz.h"
#include "FreeRTOS.h"
#include "task.h"

/* 整机控制任务：自己拥有循环和每拍顺序；通信任务只负责收发。 */
void Control_Task(void *argument)
{
    (void)argument;
    if (!ServiceTimebase1kHz_Start())
    {
        /* 无硬件节拍时保持STARTING；其他通信和系统任务仍可运行。 */
        for (;;)
            vTaskSuspend(0);
    }
    (void)SystemState_SetActive(); /* 允许控制流程，不代表全部外设已就绪。 */

    for (;;)
    {
        uint32_t now_us, dt_us;
        ServiceTimebase1kHz_Wait(&now_us, &dt_us);
        /* 新应用在此明确接入自己的Step；种子不创建电机或提交运动帧。 */
        (void)dt_us;
        HostDebug_TelemetryStep(now_us); /* 同拍取样，非阻塞提交UART发送队列。 */
        ServiceTimebase1kHz_EndPeriod(now_us);
    }
}
