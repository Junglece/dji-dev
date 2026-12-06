/* 云台Yaw控制与公开观测、调参接口。 */
#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H
#include "device/dji_motor/dji_motor.h"
/* ===== 对外参数格式和调参范围 ===== */
typedef enum { GIMBAL_SPEED_PID = 0, GIMBAL_POSITION_PID = 1 } GimbalPidLoop_e;
typedef struct
{
    float kp, ki, kd;
    float derivative_tau_s;
} GimbalPidConfig_t;
/* 主机元数据与写入口共用的允许范围，不代表适合实物的整定值。 */
#define GIMBAL_SPEED_KP_MAX 50.0f
#define GIMBAL_SPEED_KI_MAX 20.0f
#define GIMBAL_SPEED_KD_MAX 5.0f
#define GIMBAL_POSITION_KP_MAX 1000.0f
#define GIMBAL_POSITION_KI_MAX 1000.0f
#define GIMBAL_POSITION_KD_MAX 100.0f
#define GIMBAL_DERIVATIVE_TAU_MAX_S 1.0f


/* ===== 云台参数与只读默认值 ===== */
/* 云台行程、目标速率与安装方向，单位rad、rad/s和us。 */
#define YAW_MAX_SPEED_RAD_S 15.0f
/* 目标超前实测航向的最大值（160度）。小于pi，保证位置环误差不触及翻号边界。 */
#define YAW_TARGET_LEAD_MAX_RAD 2.7925268032f
/* 云台控制正向为芯片+X，IMU参考Z为芯片-X；航向和角速度同时乘同一方向系数。 */
#define YAW_IMU_DIRECTION -1.0f
#define YAW_IMU_TIMEOUT_US 10000u

#define YAW_FORWARD_RAD 5.808357f /* 安装零位：7573计数，单圈rad */

extern const GimbalPidConfig_t YAW_SPEED_PID_CONFIG;
extern const GimbalPidConfig_t YAW_POSITION_PID_CONFIG;
extern const DjiMotorConfig_t YAW_MOTOR_CONFIG;

/* ===== 对外控制结果与接口 ===== */

/* APP惯性目标/内环参考及活动增益，不冒充电机的effort请求。 */
typedef struct
{
    float heading_target_rad;
    float speed_reference_rad_s;
    GimbalPidConfig_t speed_pid, position_pid;
} GimbalYawControl_t;

/* 可调的yaw两环参数；不提供模式或运动目标的主机写入口。 */
typedef enum
{
    GIMBAL_PID_KP,
    GIMBAL_PID_KI,
    GIMBAL_PID_KD,
    GIMBAL_PID_FILTER_TIME
} GimbalPidParameter_e;
/* main调用一次；Yaw实例和命令组均成功才启用，失败不重试。 */
int GimbalControl_Init(void);
/* TIM7每拍读取统一操作指令，更新Yaw反馈与控制输出；不提交CAN。 */
void GimbalControl_Step(uint32_t now_us, uint32_t dt_us, int output_enabled);
/* 复制yaw惯性目标与PID。 */
int GimbalControl_GetYawControl(GimbalYawControl_t *out);
/* 复制yaw反馈；首帧前失败，年龄和有效位由消费者判断。 */
int GimbalControl_GetYawState(DjiMotorStateData_t *out);
/* 复制yaw本拍控制输出，不授予输出权。 */
int GimbalControl_GetYawOutput(DjiMotorOutputData_t *out);
/* 返回Yaw本拍运行状态，不代表底盘或发射机构状态。 */
int GimbalControl_IsRunning(void);
/* 修改yaw指定环的一项参数；保留其他增益、模式和目标。 */
int GimbalControl_SetYawPidParameter(GimbalPidLoop_e loop,
                                    GimbalPidParameter_e field, float value);
#endif
