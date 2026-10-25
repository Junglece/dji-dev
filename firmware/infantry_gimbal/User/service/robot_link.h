/* 整机板间通信：云台、底盘、小电脑的消息契约与本端收发。 */
#ifndef ROBOT_LINK_H
#define ROBOT_LINK_H

#include <stdint.h>

/* 云台→底盘CAN1 0x100，8B：flags、保留0、i16 vx/vy/wz，小端，单位mm/s和mrad/s。
 * 平移已按yaw关节角旋到底盘本体系。输入/关节反馈无效或未使能时仍提交零帧。 */

#define ROBOT_LINK_BUS 1u
#define ROBOT_LINK_STD_ID 0x100u
#define ROBOT_LINK_FLAG_MOTION_ENABLE 0x01u

typedef struct
{
    uint32_t submissions;  /* 每次提交尝试+1，含flags=0的安全帧 */
    uint32_t rejected;     /* Can_SubmitTx返回0的次数 */
    int16_t vx_mm_s;       /* 已旋转到底盘本体坐标系 */
    int16_t vy_mm_s;
    int16_t wz_mrad_s;
    int16_t joint_mrad;    /* 当前yaw关节角相对零位，正对底盘前方时约0 */
    uint8_t flags;
    uint8_t mode;          /* GimbalControlMode_e：0停止/1自由/2跟随/3旋转 */
} RobotLinkDiag_t;

/* 小电脑链路：姿态200Hz、目标按控制拍轮询；保留既有ID和年龄条件。 */
#define ROBOT_LINK_PC_CAN_BUS 1u
#define ROBOT_LINK_PC_POSE_STD_ID 0x300u
#define ROBOT_LINK_PC_TARGET_STD_ID 0x301u
#define ROBOT_LINK_PC_POSE_PERIOD_US 5000u
#define ROBOT_LINK_PC_YAW_MAX_AGE_US 10000u
#define ROBOT_LINK_PC_PITCH_MAX_AGE_US 100000u

typedef struct
{
    float yaw_rad;           /* 相对当前瞄准方向的水平偏角，左正。 */
    float pitch_rad;         /* 相对当前瞄准方向的仰角，抬头正。 */
    float distance_m;
    uint32_t rx_timestamp_us;
    uint8_t valid;
} RobotLinkTarget_t;

/* 调度器前创建长度1目标队列，不创建任务或启动CAN。 */
int RobotLink_Init(void);
/* 控制拍收目标、发姿态及底盘命令；不运行闭环或直接设置电机。 */
void RobotLink_Step(uint32_t now_us, int output_enabled);
/* Peek最新完整目标；首次合法帧前失败，年龄由业务消费者判断。 */
int RobotLink_GetTarget(RobotLinkTarget_t *out);
/* 复制本拍板间输出及模式，不发送命令。 */
void RobotLink_GetDiag(RobotLinkDiag_t *out);

#endif
