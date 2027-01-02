/* 云台两轴控制与公开观测/调参接口。 */
#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H
#include "device/dji_motor/dji_motor.h"
#include "robot_link.h"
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
/* 沿用板间目标的时效阈值（us）。过期后退出视觉接管，不清空队列。 */
#define GIMBAL_AIM_TIMEOUT_US ROBOT_LINK_PC_TARGET_TIMEOUT_US
/* 云台控制正向为芯片+X，IMU参考Z为芯片-X；航向和角速度同时乘同一方向系数。 */
#define YAW_IMU_DIRECTION -1.0f
#define YAW_IMU_TIMEOUT_US 10000u

#define YAW_FORWARD_RAD 5.808357f /* 安装零位：7573计数，单圈rad */

/* Pitch按编码器有符号角限位：最高330度(-30)、最低10度(+10)，跨0共40度；相对355度水平参考为抬头25度到低头15度。 */
#define PITCH_HIGHEST_RAD (-0.5235987756f)
#define PITCH_LOWEST_RAD   0.1745329252f
#define PITCH_MAX_SPEED_RAD_S 10.0f /* 外环速度输出上限约573度/秒 */
#define PITCH_GRAVITY_FF_DEFAULT_SCALE 0.0f
#define PITCH_GRAVITY_FF_MAX_SCALE 1.0f

extern const GimbalPidConfig_t YAW_SPEED_PID_CONFIG;
extern const GimbalPidConfig_t YAW_POSITION_PID_CONFIG;
extern const DjiMotorConfig_t YAW_MOTOR_CONFIG;
extern const DjiMotorConfig_t PITCH_MOTOR_CONFIG;

/* ===== 对外控制结果与接口 ===== */

/* APP惯性目标/内环参考及活动增益，不冒充电机的effort请求。 */
typedef struct
{
    float heading_target_rad;
    float speed_reference_rad_s;
    float imu_heading_rad, imu_speed_rad_s; /* 本拍实际使用的惯性反馈。 */
    uint32_t imu_timestamp_us;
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
#define GIMBAL_MOTOR_COUNT 2u
/* 调度器启动前初始化两轴；成功时写入组帧清单的两个槽。 */
int GimbalControl_Init(void);
/* TIM7每拍读取统一操作指令，更新两轴反馈与控制输出；不提交CAN。 */
void GimbalControl_Step(uint32_t now_us, uint32_t dt_us, int output_enabled);
/* 复制yaw惯性目标与PID。 */
int GimbalControl_GetYawControl(GimbalYawControl_t *out);
/* 复制本拍在线的 Yaw 反馈，首帧前或超时返回 0。 */
int GimbalControl_GetYawState(DjiMotorStateData_t *out);
/* 复制yaw本拍控制输出，不授予输出权。 */
int GimbalControl_GetYawOutput(DjiMotorOutputData_t *out);
/* 复制pitch反馈，不提供主机运动目标写入口。 */
int GimbalControl_GetPitchState(DjiMotorStateData_t *out);
/* 复制pitch单圈绝对位置目标请求。 */
int GimbalControl_GetPitchControl(DjiMotorControlData_t *out);
/* 复制pitch控制输出，含位置外环生成的目标速度。 */
int GimbalControl_GetPitchOutput(DjiMotorOutputData_t *out);
/* 返回Yaw本拍运行状态，不代表底盘或发射机构状态。 */
int GimbalControl_IsRunning(void);
/* 返回本拍两轴目标是否来自小电脑绝对目标；不表示输出许可或目标仍新鲜。 */
int GimbalControl_IsAutoAiming(void);
/* 修改yaw指定环的一项参数；保留其他增益、模式和目标。 */
int GimbalControl_SetYawPidParameter(GimbalPidLoop_e loop,
                                    GimbalPidParameter_e field, float value);
/* 仅修改pitch指定环的Kp，保留其余增益与遥控目标，下一控制拍生效。 */
int GimbalControl_SetPitchKp(DjiMotorPidLoop_e loop, float value);
/* 手动自由档的重力前馈比例，写入仅存 RAM。 */
int GimbalControl_SetPitchGravityFeedforwardScale(float scale);
/* 两个输出指针均须非空，分别返回当前比例和最近一拍的归一化前馈量。 */
void GimbalControl_GetPitchGravityFeedforward(float *scale, float *effort);
#endif
