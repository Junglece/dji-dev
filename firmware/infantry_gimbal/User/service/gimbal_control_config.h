/* 本云台电机绑定、行程、方向和已选择的PID默认值。 */
#ifndef GIMBAL_CONTROL_CONFIG_H
#define GIMBAL_CONTROL_CONFIG_H
#include "device/dji_motor/dji_motor.h"
#include "gimbal_pid.h"

/* 本APP的24V输出包线与目标速率配置；不代表其他机构、供电或负载已验证。 */
#define YAW_MAX_SPEED_RAD_S 15.0f
/* 目标超前实测航向的最大值（160度）。小于pi，保证位置环误差不触及翻号边界。 */
#define YAW_TARGET_LEAD_MAX_RAD 2.7925268032f
#define YAW_STICK_DEADBAND 20
#define YAW_REMOTE_DIRECTION -1.0f
/* 云台控制正向为芯片+X，IMU参考Z为芯片-X；航向和角速度同时乘同一方向系数。 */
#define YAW_IMU_DIRECTION -1.0f
#define YAW_IMU_TIMEOUT_US 10000u

/* 中档按实际关节夹角生成底盘追随速度；波轮出死区时暂停追随。 */
#define YAW_FORWARD_RAD 5.808357f /* 安装零位：7573计数，单圈rad */
#define YAW_FOLLOW_KP_MAX 50.0f
#define YAW_FOLLOW_KP_DEFAULT 5.0f
#define YAW_FOLLOW_KD_MAX 5.0f
#define YAW_FOLLOW_KD_DEFAULT 0.2f /* 无量纲，乘关节相对角速度 */
#define YAW_FOLLOW_MAX_RAD_S 6.0f
#define YAW_FOLLOW_DEADBAND_RAD 0.034906585f /* 2度内P项为0，D项仍抑制相对运动 */
#define YAW_CHASSIS_DIRECTION 1.0f /* 关节正误差对应正Wz */

/* Pitch单圈机械行程：最高330度(-30)，最低10度，跨0共40度。 */
#define PITCH_HIGHEST_RAD (-0.5235987756f)
#define PITCH_LOWEST_RAD   0.1745329252f
#define PITCH_STICK_DEADBAND 20
#define PITCH_REMOTE_DIRECTION -1.0f /* ch1正值抬头：编码器角减小 */
#define PITCH_TARGET_RATE_RAD_S 5.0f 
#define PITCH_MAX_SPEED_RAD_S 10.0f /* 外环速度输出上限约573度/秒 */

/* 云台系平移与人工旋转请求；线上ID和字节格式归robot_link。 */
#define GIMBAL_TRANSLATION_MAX_MM_S 3750 /* 底盘增益0.8后为3m/s。 */
#define GIMBAL_SPIN_MAX_MRAD_S 12566 /* 约2圈/s；跟随PD的独立限幅不变。 */
#define GIMBAL_TRANSLATION_DEADBAND 20
#define GIMBAL_VX_DIRECTION (1.0f)  /* ch3前推为正 → Vx前正 */
#define GIMBAL_VY_DIRECTION (-1.0f) /* ch2右推为正 → Vy左正 */
#define GIMBAL_WZ_DIRECTION (1.0f)

extern const GimbalPidConfig_t YAW_SPEED_PID_CONFIG;
extern const GimbalPidConfig_t YAW_POSITION_PID_CONFIG;
extern const DjiMotorConfig_t YAW_MOTOR_CONFIG;
extern const DjiMotorConfig_t PITCH_MOTOR_CONFIG;
#endif
