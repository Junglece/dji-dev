/* 整机板间通信：云台、底盘、小电脑的消息契约与本端收发。 */
#ifndef ROBOT_LINK_H
#define ROBOT_LINK_H

#include <stdint.h>
#include "robot_can_ids.h"
#include "robot_link_ui.h"
#include "robot_link_referee.h"

/* 云台→底盘CAN1 0x100，8B：flags、保留0、i16 vx/vy/wz，小端，单位mm/s和mrad/s。
 * 平移已按yaw关节角旋到底盘本体系。输入/关节反馈无效或未使能时仍提交零帧。 */

#define ROBOT_LINK_BUS 0u /* CAN1 */
#define ROBOT_LINK_FLAG_MOTION_ENABLE 0x01u

typedef struct
{
    uint32_t submissions;  /* 每次提交尝试+1，含flags=0的安全帧 */
    uint32_t rejected;     /* Can_SubmitTx返回0的次数 */
} RobotLinkDiag_t;

/* 小电脑链路：姿态200Hz、目标按控制拍轮询；保留既有ID和年龄条件。 */
#define ROBOT_LINK_PC_CAN_BUS 0u /* CAN1 */
#define ROBOT_LINK_PC_POSE_PERIOD_US 5000u
#define ROBOT_LINK_PC_YAW_MAX_AGE_US 10000u
#define ROBOT_LINK_PC_PITCH_MAX_AGE_US 100000u
/* 0x301 共用时效阈值（us）。年龄达到阈值即过期，各消费者独立处理超时。 */
#define ROBOT_LINK_PC_TARGET_TIMEOUT_US 100000u

typedef struct
{
    float yaw_rad;           /* 绝对航向，与0x300 yaw同坐标系，[-pi,pi)。 */
    float pitch_rad;         /* 绝对机械仰角，与0x300 pitch同坐标系，抬头正。 */
    float distance_m;        /* 原点到目标中心的直线距离；0表示未提供。 */
    uint32_t rx_timestamp_us; /* 本板 CAN 收帧时刻，非图像采集时刻。 */
    uint8_t valid;            /* 仅表示本帧有目标，不代表数据仍新鲜或云台已接管。 */
    uint8_t fire_allowed;    /* 0x301 byte6 bit1：1=小电脑允许发射；与valid无关。 */
} RobotLinkAutoAimTarget_t;

/* 调度器前创建长度1目标队列，不创建任务或启动CAN。 */
int RobotLink_Init(void);
/* 周期末发送本端姿态和已生成的底盘命令；不生成运动目标。 */
void RobotLink_Send(uint32_t now_us, int output_enabled);
/* 周期末读取Board原始帧、按约定解码并发布；供下一拍业务使用。 */
void RobotLink_Receive(void);
/* 复制最近一帧合法结果，不出队、不续期。返回 0 时不改写 out，返回 1 也可能已过期。 */
int RobotLink_GetAutoAimTarget(RobotLinkAutoAimTarget_t *out);
/* Peek底盘转发的裁判结果；各类按各自CAN接收时间判断年龄。 */
int RobotLink_GetRefereeData(RobotLinkRefereeData_t *out);
/* 复制 0x100 底盘命令的提交计数，不统计姿态、UI 和诊断帧。 */
void RobotLink_GetDiag(RobotLinkDiag_t *out);

#endif
