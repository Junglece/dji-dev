/* 1kHz电机测试控制拍：命令→反馈/PID→重读许可→完整CAN2组→遥测。 */
#include "task_control.h"
#include "motor_test.h"
#include "host_motor_test.h"
#include "system_state.h"
#include "service_timebase_1khz.h"
#include "host_debug.h"
#include "FreeRTOS.h"
#include "task.h"

/* TIM7为唯一节拍，串口断开不清除RAM中的活动请求。 */
void Control_Task(void *argument)
{
    (void)argument;
    if (!ServiceTimebase1kHz_Start())
        for (;;) vTaskSuspend(0);
    (void)SystemState_SetActive();
    for (;;)
    {
        uint32_t now_us, dt_us;
        ServiceTimebase1kHz_Wait(&now_us, &dt_us);
        HostMotorTest_ApplyPending(SystemState_OutputAllowed());
        MotorTest_Step(now_us, dt_us, SystemState_OutputAllowed());
        (void)DjiMotor_Submit( SystemState_OutputAllowed(), 0);
        HostDebug_TelemetryStep(now_us);
        ServiceTimebase1kHz_EndPeriod(now_us);
    }
}
