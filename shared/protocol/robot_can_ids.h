/* 整机消息标准CAN ID；号段分配见CAN设备与ID表，端口绑定归各板。 */
#ifndef ROBOT_CAN_IDS_H
#define ROBOT_CAN_IDS_H

/* 云台→底盘0x100..0x10F：运动命令与状态。 */
#define ROBOT_LINK_STD_ID              0x100u
#define ROBOT_LINK_UI_STATUS_STD_ID    0x101u /* 云台实际角度与模式，100Hz。 */

/* 底盘→云台0x110..0x11F：裁判结果；BASE_ID+消息编号。 */
#define ROBOT_LINK_REFEREE_BASE_ID     0x110u

/* 云台↔小电脑0x300..0x33F：实际姿态与目标。 */
#define ROBOT_LINK_PC_POSE_STD_ID      0x300u
#define ROBOT_LINK_PC_TARGET_STD_ID    0x301u

/* Optional Generic Gimbal CAN diagnostic. These IDs carry no control requests. */
#define ROBOT_LINK_ANGLE_SAMPLE_STD_ID 0x310u
#define ROBOT_LINK_ANGLE_ECHO_STD_ID   0x311u
#define ROBOT_LINK_ANGLE_ECHO_TAG      0xD647u

#endif
