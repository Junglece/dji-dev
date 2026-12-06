/* 工程达妙装配号段；物理总线各自编号，slot为0..7。 */
#ifndef DM_MOTOR_CAN_IDS_H
#define DM_MOTOR_CAN_IDS_H

#define DM_CAN_SLOT_COUNT  8u
#define DM_CAN_ESC_ID(slot) (0x081u + (slot))
#define DM_CAN_MST_ID(slot) (0x391u + (slot))

#endif
