/* 四轮本体速度逆解、统一缩放和逐轮控制组合。 */
#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include <stdint.h>
#include "robot_link.h"
#include "device/dji_motor/dji_motor.h"

/* 本体逆解→轮速同比缩放→四台PID→组功率处理，不创建任务或重复旋转坐标。 */

typedef struct
{
    float limit_w;
    uint8_t enabled;
} ChassisPowerConfig_t;

typedef struct
{
    float target_rotor_rad_s[4];   /* 逆解+缩放后的目标（转子侧） */
    float applied_wz_rad_s;        /* 经过斜坡的 Wz */
    float scale;                   /* 统一缩放系数，1.0 = 未缩放 */
    float age_ms;                  /* 命令年龄 */
    RobotLinkCommand_t command; /* 唯一的活动板间命令，供控制与观测共用。 */
    RobotLinkRxDiag_t link;
    uint32_t steps, active_steps;
    uint32_t zero_cmd_timeout, zero_cmd_flag, zero_cmd_invalid, zero_cmd_gate;
    uint8_t enabled;
    DjiMotorPowerResult_t power;
} ChassisControlDiag_t;

/* 调度器启动前调用：初始化 4 个 M3508 并建立 CAN 命令组。返回 0 = 成功。 */
int ChassisControl_Init(void);

/* 每个控制拍调用一次；output_allowed 来自 SystemState_OutputAllowed()。 */
void ChassisControl_Step(uint32_t now_us, uint32_t dt_us, int output_allowed);

void ChassisControl_GetDiag(ChassisControlDiag_t *out);

/* 只修改功率预算或启用位，不改变电机目标/PID/APP输出权限；非法值不写入。 */
int ChassisControl_SetPowerLimit(float limit_w);
int ChassisControl_SetPowerLimitEnabled(int enabled);
/* 复制同一份活动RAM配置。 */
void ChassisControl_GetPowerConfig(ChassisPowerConfig_t *out);

/* 初始化结果：0成功，-1电机实例失败，-2命令组失败，-99未调用；失败只禁用电机控制。 */
int ChassisControl_InitResult(void);

/* 单个电机的只读视图，供遥测使用；index: 0=左前 1=左后 2=右后 3=右前。 */
typedef struct
{
    float target_rotor_rad_s;
    float meas_speed_rad_s;
    float command_raw;
    float requested_command_raw; /* 组功率缩放前的PID请求。 */
    float temperature_c;
    uint32_t feedback_reads; /* 成功解析调用次数，包含重复读取。 */
    uint8_t online;
    uint8_t feedback_valid;
    uint8_t temperature_valid;
} ChassisMotorView_t;

int ChassisControl_GetMotorView(uint8_t index, ChassisMotorView_t *out);

#endif /* CHASSIS_CONTROL_H */
