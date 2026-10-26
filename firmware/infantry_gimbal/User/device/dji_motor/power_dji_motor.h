/* 功率模型及跨模块校验；组缩放通过dji_motor.h调用。 */
#ifndef POWER_DJI_MOTOR_H
#define POWER_DJI_MOTOR_H
#include "transport_dji_motor.h"

/* P=c0+c1*x+c2*w+c3*x*w+c4*x*x+c5*w*w，P为模型W，w为转子rad/s。
 * x=command_raw*command_to_input；M3508+C620的x为指令电流A，不用反馈current_raw代替。
 * 系数单位须使各项均为W；减速比及输出轴速度不在此公式中重复换算。 */
typedef struct
{
    DjiMotorModel_e motor_model;
    DjiMotorDriveMode_e drive_mode;
    float command_to_input;
    float constant_w, input_linear, speed_linear;
    float input_speed, input_squared, speed_squared;
} DjiMotorPowerModel_t;

/* 同车M3508+C620既有拟合；其他型号没有真实系数时不套用。 */
extern const DjiMotorPowerModel_t DJI_POWER_MODEL_M3508_C620;

/* 校验系数有限、指令换算为正、二次输入损耗非负。 */
int DjiMotorPower_IsModelValid(const DjiMotorPowerModel_t *model);
#endif
