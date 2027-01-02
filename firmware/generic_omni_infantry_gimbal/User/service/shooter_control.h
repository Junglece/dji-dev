/* 摩擦轮和拨盘绑定、预转及拨盘许可。 */
#ifndef SHOOTER_CONTROL_H
#define SHOOTER_CONTROL_H

#include "device/dji_motor/dji_motor.h"

#define SHOOTER_MOTOR_COUNT 3u

/* 调度器启动前登记三台电机；成功时写入组帧清单的三个槽。 */
int ShooterControl_Init(void);
/* 每拍计算输出，由控制任务统一提交 CAN。output_enabled 表示系统阶段许可，不等同于遥控模式。 */
void ShooterControl_Step(uint32_t now_us, uint32_t dt_us, int output_enabled);
#endif
