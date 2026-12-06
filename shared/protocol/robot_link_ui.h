/* 云台→底盘显示状态：0x101/8B/小端，角度mrad，保留字节为0。 */
#ifndef ROBOT_LINK_UI_H
#define ROBOT_LINK_UI_H
#include <stdint.h>
#include "robot_can_ids.h"
#define ROBOT_UI_YAW_VALID   1u
#define ROBOT_UI_PITCH_VALID 2u
#define ROBOT_UI_MODE_VALID  4u
#define ROBOT_UI_PERIOD_US   10000u
#define ROBOT_UI_TIMEOUT_US  100000u
typedef enum
{
    ROBOT_UI_STOP,
    ROBOT_UI_FREE,
    ROBOT_UI_FOLLOW,
    ROBOT_UI_SPIN
} RobotUiMode_e;
/* 原CAN到达时间；读取成功不代表仍新鲜。 */
typedef struct
{
    float yaw_joint_rad, pitch_rad; /* 实际关节角；Pitch水平0、抬头正。 */
    uint32_t rx_timestamp_us;
    uint8_t flags, mode;
} RobotLinkUiState_t;
#endif
