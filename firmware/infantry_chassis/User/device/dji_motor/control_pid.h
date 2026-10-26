/* 设备私有纯C PID，实测dt和独立状态，不操作硬件。 */
#ifndef CONTROL_DJI_MOTOR_PID_H
#define CONTROL_DJI_MOTOR_PID_H
#include <stdint.h>

typedef enum
{
    DJI_MOTOR_SPEED_PID = 0,
    DJI_MOTOR_POSITION_PID = 1
} DjiMotorPidLoop_e;
/* 增益单位：Kp=输出/误差，Ki=输出/(误差*s)，Kd=输出*s/误差。
 * 电机位置环：误差rad、输出rad/s；速度环：误差rad/s、输出归一化effort。 */
typedef struct
{
    float kp, ki, kd;
    float derivative_tau_s; /* 测量微分低通时间常数，0关闭，单位s。 */
} DjiMotorPidConfig_t;

/* 电机PID允许范围；具体机构的初始增益由APP提供。 */
#define DJI_MOTOR_SPEED_KP_MAX        50.0f
#define DJI_MOTOR_SPEED_KI_MAX        20.0f
#define DJI_MOTOR_SPEED_KD_MAX        5.0f
#define DJI_MOTOR_POSITION_KP_MAX     1000.0f
#define DJI_MOTOR_POSITION_KI_MAX     1000.0f
#define DJI_MOTOR_POSITION_KD_MAX     100.0f
#define DJI_MOTOR_DERIVATIVE_TAU_MAX_S 1.0f

/* 纯C PID，状态与参数显式传入，dt_s单位为秒。条件积分，Ki=0时积分为0；微分作用在测量值。 */
typedef struct
{
    float kp, ki, kd;
    float out_min, out_max;
    float integral; /* 已乘Ki的积分输出，与out_min/out_max同单位。 */
    float prev_measured;
    float derivative_tau_s; /* 0=原始测量微分，>0=一阶低通时间常数 */
    float filtered_derivative;
    float input_period; /* 0=普通变量；>0=圆周变量，误差/测量差按半周期折返 */
    uint8_t have_prev;
} DjiMotorPid_t;

/* 初始化一份PID参数与历史。 */
void DjiMotorPid_Init(DjiMotorPid_t *pid, float kp, float ki, float kd, float out_min, float out_max);
/* 清积分/微分历史，保留增益和限幅。 */
void DjiMotorPid_Reset(DjiMotorPid_t *pid);
/* setpoint/measured须同单位、同参考及同方向，dt_s为秒；返回限幅输出，非法误差/微分归零。 */
float DjiMotorPid_Step(DjiMotorPid_t *pid, float setpoint, float measured, float dt_s);
#endif
