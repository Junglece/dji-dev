/* 云台板生成的底盘运动命令；不执行四轮PID，不编码CAN。 */
#ifndef CHASSIS_COMMAND_H
#define CHASSIS_COMMAND_H
#include "operator_command.h"

#define CHASSIS_FOLLOW_KP_DEFAULT 5.0f
#define CHASSIS_FOLLOW_KP_MAX 50.0f
#define CHASSIS_FOLLOW_KD_DEFAULT 0.2f
#define CHASSIS_FOLLOW_KD_MAX 5.0f

typedef struct
{
    int16_t vx_mm_s, vy_mm_s, wz_mrad_s; /* 已转换到底盘坐标系。 */
    int16_t joint_mrad;                 /* 本拍采用的Yaw相对角，供观测。 */
    OperatorMode_e mode;
    uint8_t enabled;
} ChassisCommand_t;

/* 每拍组合统一操作指令与实际关节姿态，形成完整底盘命令。 */
void ChassisCommand_Step(uint32_t now_us, int output_enabled);
/* 复制完整结果；同拍业务与通信直接使用，不增加结果队列。 */
void ChassisCommand_GetOutput(ChassisCommand_t *out);
/* Host调参入口，仅修改本模块RAM中的跟随P或D。 */
int ChassisCommand_SetFollowKp(float value);
int ChassisCommand_SetFollowKd(float value);
/* 返回当前跟随增益，不保存在云台控制或通信模块中。 */
float ChassisCommand_GetFollowKp(void);
float ChassisCommand_GetFollowKd(void);
#endif
