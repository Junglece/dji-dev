/* 实际姿态：安装参数、计算输入、完整结果及公开调用入口。 */
#ifndef ROBOT_KINEMATICS_H
#define ROBOT_KINEMATICS_H
#include <stdint.h>

/* ===== 安装参考与配置格式 ===== */
#define ROBOT_PITCH_HORIZONTAL_RAD 6.1959188446f /* 水平位置编码器角355度；反馈与视觉目标换算共用，待实物水平确认。 */
#define ROBOT_PITCH_DIRECTION (-1.0f)           /* 编码器减小对应抬头。 */
/* 首版仅计算角度，各安装平移按0处理，不输出已测量空间位置。 */

typedef struct
{
    float yaw_zero_rad, pitch_zero_rad;
    float yaw_direction, pitch_direction, heading_direction;
} RobotKinematicsConfig_t;

/* ===== 显式计算输入 ===== */
enum
{
    ROBOT_STATE_YAW_JOINT_VALID = 1u,
    ROBOT_STATE_PITCH_VALID = 2u,
    ROBOT_STATE_HEADING_VALID = 4u
};
typedef struct
{
    float yaw_encoder_rad, pitch_encoder_rad, imu_yaw_rad;
    float yaw_motor_speed_rad_s;
    uint32_t yaw_timestamp_us, pitch_timestamp_us, imu_timestamp_us;
    uint8_t valid_flags;
} RobotKinematicsInput_t;

/* ===== 完整姿态结果：保留各来源接收时间 ===== */
typedef struct
{
    float yaw_joint_speed_rad_s; /* 编码器关节相对角速度，供底盘跟随D项。 */
    float yaw_joint_rad;       /* 相对底盘前向，沿用现有关节正向。 */
    float pitch_rad;           /* 相对云台底座的机械仰角，抬头为正。 */
    float yaw_heading_rad;     /* IMU航向，沿用现有控制方向，非地理北向。 */
    uint32_t yaw_timestamp_us;
    uint32_t pitch_timestamp_us;
    uint32_t imu_timestamp_us;
    uint8_t valid_flags;       /* 来源有效，不代表样本仍新鲜。 */
} RobotState_t;

/* ===== 公开计算、发布和读取接口 ===== */
extern const RobotKinematicsConfig_t ROBOT_KINEMATICS_CONFIG;
/* 纯计算：显式输入和配置；只换算有限且有效的来源，不读设备或队列。 */
void RobotKinematics_Calculate(const RobotKinematicsInput_t *input,
    const RobotKinematicsConfig_t *config, RobotState_t *out);
/* 调度器前创建私有长度1姿态队列；消费者只通过GetOutput读取副本。 */
int RobotKinematics_Init(void);
/* 控制拍更新电机反馈后调用；完整发布，不修改任何来源时间或运动目标。 */
void RobotKinematics_Step(void);
/* Peek完整副本；首次发布前失败，失败不改out。 */
int RobotKinematics_GetOutput(RobotState_t *out);
#endif
