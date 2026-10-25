/* 整机板间运动命令约定；Board搬运原始帧，ChassisControl读取并解码。 */
#ifndef ROBOT_LINK_H
#define ROBOT_LINK_H
#include <stdint.h>

#define ROBOT_LINK_BUS 1u
#define ROBOT_LINK_STD_ID 0x100u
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
#endif
