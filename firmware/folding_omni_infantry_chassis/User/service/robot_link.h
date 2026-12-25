/* 底盘整机通信：运动命令的读取/解码/副本，以及裁判数据转发。 */
#ifndef ROBOT_LINK_H
#define ROBOT_LINK_H
#include <stdint.h>
#include "robot_can_ids.h"
#include "robot_link_ui.h"
#include "robot_link_referee.h"

#define ROBOT_LINK_BUS 0u /* CAN1 */
#define ROBOT_LINK_DLC 8u
#define ROBOT_LINK_FLAG_MOTION_ENABLE 0x01u
#define ROBOT_LINK_FLAG_RESERVED_MASK 0xFEu

/* 底盘本体系：前正/左正；保留CAN到达时间，不用解析时间续期。 */
typedef struct
{
    float vx_mm_s, vy_mm_s, wz_mrad_s;
    uint32_t rx_timestamp_us;
    uint8_t flags, valid;
} RobotLinkCommand_t;

/* 仅保留主机目录使用的接收统计；同一原始版本只计一次。 */
typedef struct
{
    uint32_t frames, rejected_dlc, rejected_reserved;
} RobotLinkRxDiag_t;
/* 控制拍开始读取Board原始帧，校验并保存最新运动命令；不运行电机。 */
void RobotLink_Receive(void);
/* 复制命令；首次合法帧前返回0且副本valid=0，成功不代表未超时。 */
int RobotLink_GetCommand(RobotLinkCommand_t *out);
/* 仅由控制任务在命令超时时调用。 */
void RobotLink_ExpireCommand(void);
/* 复制接收计数，读取不触发接收。 */
void RobotLink_GetRxDiag(RobotLinkRxDiag_t *out);
/* 控制拍末尾转发新收到的裁判信息；不执行功率/热量决策。 */
void RobotLink_Send(void);
/* 复制最新显示状态；首次合法帧前失败且不改out，不刷新来源时间。 */
int RobotLink_GetUiState(RobotLinkUiState_t *out);
#endif
