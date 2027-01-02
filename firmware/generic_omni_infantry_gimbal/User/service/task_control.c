/* TIM7释放的控制任务，执行顺序在本文件显式列出。 */
#include "task_control.h"
#include "system_state.h"
#include "gimbal_control.h"
#include "shooter_control.h"
#include "robot_kinematics.h"
#include "robot_link.h"
#include "operator_command.h"
#include "chassis_command.h"
#include "service_timebase_1khz.h"
#include "FreeRTOS.h"
#include "task.h"

/* 控制拍先读操作指令和上一拍发布的板间数据，提交电机输出后再收发整机消息。 */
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
        int output_enabled;
        ServiceTimebase1kHz_Wait(&now_us, &dt_us);
        OperatorCommand_Step(now_us);
        GimbalControl_Step(now_us, dt_us, SystemState_OutputAllowed());
        ShooterControl_Step(now_us, dt_us, SystemState_OutputAllowed());
        RobotKinematics_Step(); /* 只发布实际角度，不改变运动目标。 */
        ChassisCommand_Step(SystemState_OutputAllowed());
        /* 提交前重读系统阶段，避免进入维护后仍提交旧输出。这里不判断遥控档位。 */
        output_enabled = SystemState_OutputAllowed();
        (void)DjiMotor_Submit(output_enabled, 0);
        RobotLink_Send(now_us, SystemState_OutputAllowed());
        RobotLink_Receive(); /* 更新收到的整机信息，下一拍业务使用。 */
        ServiceTimebase1kHz_EndPeriod(now_us);
    }
}
