/* TIM7释放的控制任务，执行顺序在本文件显式列出。 */
#include "task_control.h"
#include "system_state.h"
#include "host_debug.h"
#include "service_timebase_1khz.h"
#include "chassis_control.h"
#include "robot_link.h"
#include "infantry_ui.h"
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
        RobotLink_Receive(); /* 本拍命令仍在本拍运动计算之前更新。 */
        ChassisControl_Step(now_us, dt_us, SystemState_OutputAllowed());
        /* 全部运动模块算完后提交；重读开关，维护态不提交旧的非零输出。 */
        ChassisControl_Submit(SystemState_OutputAllowed());
        HostDebug_TelemetryStep(now_us); /* 同拍取样，非阻塞提交UART发送队列。 */
        RobotLink_Send(); /* 独立转发裁判信息，不参与底盘运动计算。 */
        InfantryUi_Step(now_us); /* 非阻塞且内部限频，比赛画面只从公开接口取状态。 */
        ServiceTimebase1kHz_EndPeriod(now_us);
    }
}
