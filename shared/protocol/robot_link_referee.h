/* 底盘到云台的裁判消息约定；普通C类型，不依赖Device、HAL或RTOS。 */
#ifndef ROBOT_LINK_REFEREE_H
#define ROBOT_LINK_REFEREE_H
#include <stdint.h>
#include "robot_can_ids.h"

#define ROBOT_LINK_REFEREE_BUS 0u /* CAN1 */
/* CAN ID = BASE_ID + 消息编号；received_mask的同编号bit表示曾收到。 */
typedef enum
{
    ROBOT_REFEREE_STATUS = 0, /* 0x110，8B：u16冷却/热量上限/弹速cm/s，u8供电位/机器人ID。 */
    ROBOT_REFEREE_HEAT,       /* 0x111，6B：u16缓冲能量/17mm热量/42mm热量。 */
    ROBOT_REFEREE_BUFF,       /* 0x112，8B：与裁判0x0204载荷相同。 */
    ROBOT_REFEREE_AMMO,       /* 0x113，8B：与裁判0x0208载荷相同。 */
    ROBOT_REFEREE_SHOOT,      /* 0x114，7B：与裁判0x0207载荷相同。 */
    ROBOT_REFEREE_GAME,       /* 0x115，3B：u8类型低4bit/阶段高4bit，u16剩余秒。 */
    ROBOT_REFEREE_COUNT
} RobotRefereeMessage_e;

/* 以下时间均为云台本地CAN接收时刻；各消息独立，不跨板比较绝对时钟。 */
typedef struct
{
    uint32_t rx_timestamp_us;
    uint16_t cooling_per_s, heat_limit;
    float bullet_speed_limit_m_s; /* 线上0.01m/s，解码后恢复m/s。 */
    uint8_t power_output_flags, robot_id; /* bit0云台、bit1底盘、bit2发射供电。 */
} RobotRefereeStatus_t;
typedef struct
{
    uint32_t rx_timestamp_us;
    uint16_t buffer_energy_j, heat_17mm, heat_42mm;
} RobotRefereeHeat_t;
typedef struct
{
    uint32_t rx_timestamp_us;
    uint16_t cooling_extra_per_s, attack_percent;
    uint8_t recovery_percent, defense_percent, vulnerability_percent, energy_flags;
} RobotRefereeBuff_t;
typedef struct
{
    uint32_t rx_timestamp_us;
    uint16_t allowance_17mm, allowance_42mm, gold, fortress_allowance_17mm;
} RobotRefereeAmmo_t;
typedef struct
{
    uint32_t rx_timestamp_us;
    float initial_speed_m_s;
    uint8_t bullet_type, shooter_id, frequency_hz;
} RobotRefereeShoot_t;
typedef struct
{
    uint32_t rx_timestamp_us;
    uint16_t stage_remaining_s;
    uint8_t type, progress;
} RobotRefereeGame_t;
typedef struct
{
    uint32_t received_mask;
    RobotRefereeStatus_t status;
    RobotRefereeHeat_t heat;
    RobotRefereeBuff_t buff;
    RobotRefereeAmmo_t ammo;
    RobotRefereeShoot_t shoot;
    RobotRefereeGame_t game;
} RobotLinkRefereeData_t;
#endif
