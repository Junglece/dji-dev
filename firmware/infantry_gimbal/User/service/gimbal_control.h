/* 云台两轴控制及中档底盘追随。 */
#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H
#include "device/dji_motor/dji_motor.h"
#include "gimbal_pid.h"

/* APP惯性目标/内环参考及活动增益，不冒充电机的effort请求。 */
typedef struct
{
    float heading_target_rad;
    float speed_reference_rad_s;
    GimbalPidConfig_t speed_pid, position_pid;
} GimbalYawControl_t;

typedef enum
{
    GIMBAL_CONTROL_STOP = 0,
    GIMBAL_CONTROL_FREE = 1,   /* 上档：yaw惯性自稳、底盘波轮旋转 */
    GIMBAL_CONTROL_FOLLOW = 2, /* 中档：yaw惯性自稳、底盘追随实际云台方向 */
    GIMBAL_CONTROL_SPIN = 3    /* 中档波轮：yaw惯性自稳、底盘人工旋转 */
} GimbalControlMode_e;
typedef struct
{
    uint8_t remote_online;
    GimbalControlMode_e mode;
    float chassis_wz_rad_s;   /* FOLLOW时底盘追随速度 */
} GimbalControlStatus_t;
/* 可调的yaw两环参数；不提供模式或运动目标的主机写入口。 */
typedef enum
{
    GIMBAL_PID_KP,
    GIMBAL_PID_KI,
    GIMBAL_PID_KD,
    GIMBAL_PID_FILTER_TIME
} GimbalPidParameter_e;
/* main调用一次；两台实例与yaw命令组全部成功才启用，失败不重试。 */
int GimbalControl_Init(void);
/* TIM7每拍更新惯性航向、底盘追随速度和两轴输出；不提交CAN。 */
void GimbalControl_Step(uint32_t now_us, uint32_t dt_us, int output_enabled);
/* 复制yaw惯性目标与PID。 */
int GimbalControl_GetYawControl(GimbalYawControl_t *out);
/* 复制yaw反馈；首帧前失败，年龄和有效位由消费者判断。 */
int GimbalControl_GetYawState(DjiMotorStateData_t *out);
/* 复制yaw本拍控制输出，不授予输出权。 */
int GimbalControl_GetYawOutput(DjiMotorOutputData_t *out);
/* 复制pitch反馈，不提供主机运动目标写入口。 */
int GimbalControl_GetPitchState(DjiMotorStateData_t *out);
/* 复制pitch单圈绝对位置目标请求。 */
int GimbalControl_GetPitchControl(DjiMotorControlData_t *out);
/* 复制pitch控制输出，含位置外环生成的目标速度。 */
int GimbalControl_GetPitchOutput(DjiMotorOutputData_t *out);
/* 复制遥控状态、协调模式与本拍底盘Wz；航向目标从GetYawControl读取。 */
void GimbalControl_GetStatus(GimbalControlStatus_t *out);
/* 修改yaw指定环的一项参数；保留其他增益、模式和目标。 */
int GimbalControl_SetYawPidParameter(GimbalPidLoop_e loop,
                                    GimbalPidParameter_e field, float value);
/* 仅修改pitch指定环的Kp，保留其余增益与遥控目标，下一控制拍生效。 */
int GimbalControl_SetPitchKp(DjiMotorPidLoop_e loop, float value);
/* 底盘追随P只改RAM，范围0..50；不修改yaw电机PID。 */
int GimbalControl_SetFollowKp(float value);
/* 读取当前底盘追随增益。 */
float GimbalControl_GetFollowKp(void);
/* 修改底盘追随D，范围0..5；默认值见gimbal_control_config，不改惯性PID。 */
int GimbalControl_SetFollowKd(float value);
/* 读取当前底盘追随D。 */
float GimbalControl_GetFollowKd(void);
#endif
