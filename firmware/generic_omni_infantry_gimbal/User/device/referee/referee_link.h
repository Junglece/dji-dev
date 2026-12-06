/* 裁判链路公开接口：接收结果、交互发送和诊断；不决定机器人业务。 */
#ifndef REFEREE_LINK_H
#define REFEREE_LINK_H

#include <stdint.h>
#include "board/board_uart.h"

/* 每种消息独立到达；received_mask表示曾收到，是否过期由消费者判断。 */
#define REFEREE_RECEIVED_GAME              (1u << 0u)
#define REFEREE_RECEIVED_STATUS            (1u << 1u)
#define REFEREE_RECEIVED_HEAT              (1u << 2u)
#define REFEREE_RECEIVED_HURT              (1u << 3u)
#define REFEREE_RECEIVED_SHOOT             (1u << 4u)
#define REFEREE_RECEIVED_AMMO              (1u << 5u)
#define REFEREE_RECEIVED_RESULT            (1u << 6u)
#define REFEREE_RECEIVED_HP                (1u << 7u)
#define REFEREE_RECEIVED_FIELD             (1u << 8u)
#define REFEREE_RECEIVED_WARNING           (1u << 9u)
#define REFEREE_RECEIVED_DART              (1u << 10u)
#define REFEREE_RECEIVED_POSITION          (1u << 11u)
#define REFEREE_RECEIVED_BUFF              (1u << 12u)
#define REFEREE_RECEIVED_RFID              (1u << 13u)
#define REFEREE_RECEIVED_DART_COMMAND      (1u << 14u)
#define REFEREE_RECEIVED_GROUND_POSITION   (1u << 15u)
#define REFEREE_RECEIVED_RADAR_MARK        (1u << 16u)
#define REFEREE_RECEIVED_SENTRY            (1u << 17u)
#define REFEREE_RECEIVED_RADAR             (1u << 18u)
#define REFEREE_RECEIVED_INTERACTION       (1u << 19u)
#define REFEREE_RECEIVED_MAP_COMMAND       (1u << 20u)

typedef struct
{
    uint32_t timestamp_us; /* 本消息的板端接收完成时刻，非服务器时间。 */
    uint64_t sync_timestamp; /* 协议原值，NTP未同步时不视为有效绝对时间。 */
    uint16_t stage_remaining_s;
    uint8_t type, progress;
} RefereeGame_t;

typedef struct
{
    uint32_t timestamp_us;
    uint8_t robot_id, level;
    uint16_t hp, hp_max;
    uint16_t cooling_per_s, heat_limit;
    uint16_t chassis_power_limit_w;
    float bullet_speed_limit_m_s;
    uint8_t power_output_flags; /* bit0云台、bit1底盘、bit2发射供电；不是APP许可。 */
} RefereeRobotStatus_t;

typedef struct
{
    uint32_t timestamp_us;
    uint16_t buffer_energy_j;
    uint16_t heat_17mm, heat_42mm;
} RefereeHeat_t;

typedef struct
{
    uint32_t timestamp_us;
    uint8_t armor_id, reason;
} RefereeHurt_t;

typedef struct
{
    uint32_t timestamp_us;
    uint8_t bullet_type, shooter_id, frequency_hz;
    float initial_speed_m_s;
} RefereeShoot_t;

typedef struct
{
    uint32_t timestamp_us;
    uint16_t allowance_17mm, allowance_42mm, gold, fortress_allowance_17mm;
} RefereeAmmo_t;

/* 场地消息：保留协议位图，业务按官方位定义取值，不在Device解释策略。 */
typedef struct
{
    uint32_t timestamp_us;
    uint8_t winner; /* 0平局，1红方，2蓝方。 */
} RefereeResult_t;

typedef struct
{
    uint32_t timestamp_us;
    uint16_t ally_hero_hp, ally_engineer_hp, ally_infantry_3_hp, ally_infantry_4_hp;
    int16_t damage_difference; /* 己方总伤害减对方总伤害。 */
    uint16_t ally_sentry_hp, ally_outpost_hp, ally_base_hp;
    uint16_t enemy_outpost_hp, enemy_base_hp;
} RefereeHp_t;

typedef struct
{
    uint32_t timestamp_us;
    uint32_t flags; /* 0x0101原始场地状态位图，含占领、能量机关及飞镖命中信息。 */
} RefereeField_t;

typedef struct
{
    uint32_t timestamp_us;
    uint8_t level, robot_id, count;
} RefereeWarning_t;

typedef struct
{
    uint32_t timestamp_us;
    uint8_t remaining_s, last_target, hit_count, selected_target;
} RefereeDart_t;

typedef struct
{
    uint32_t timestamp_us;
    float x_m, y_m, heading_deg; /* 测速模块朝向，正北为0度。 */
} RefereePosition_t;

typedef struct
{
    uint32_t timestamp_us;
    uint16_t cooling_extra_per_s; /* 直接增加的冷却量，不是百分比。 */
    uint16_t attack_percent;
    uint8_t recovery_percent, defense_percent, vulnerability_percent;
    uint8_t energy_flags; /* bit0..6分别表示能量>=125/100/50/30/15/5/1%，不是百分比数值。 */
} RefereeBuff_t;

typedef struct
{
    uint32_t timestamp_us;
    uint32_t flags; /* 0x0209的前32个RFID检测位。 */
    uint8_t tunnel_flags; /* 对方隧道6个检测位，按协议顺序。 */
} RefereeRfid_t;

typedef struct
{
    uint32_t timestamp_us;
    uint16_t target_change_remaining_s, launch_command_remaining_s;
    uint8_t opening_status; /* 0已开启，1关闭，2开关过程中。 */
} RefereeDartCommand_t;

typedef struct
{
    float x_m, y_m;
} RefereePoint_t;

typedef struct
{
    uint32_t timestamp_us;
    RefereePoint_t hero, engineer, infantry_3, infantry_4;
} RefereeGroundPosition_t;

typedef struct
{
    uint32_t timestamp_us;
    uint16_t flags; /* 0x020C：敌我标记状态及空中激光/反制状态，不是进度百分比。 */
} RefereeRadarMark_t;

typedef struct
{
    uint32_t timestamp_us;
    uint32_t exchange_flags; /* 0x020D：兑换弹量/次数、复活条件及金币需求位域。 */
    uint16_t posture_flags; /* 脱战、剩余可兑换数、姿态、机关可激活及强化位域。 */
    uint8_t posture_remaining_s[3]; /* 进攻、防御、移动。 */
    uint8_t enhanced_remaining_s[3]; /* 强化进攻、防御、移动。 */
} RefereeSentry_t;

typedef struct
{
    uint32_t timestamp_us;
    uint8_t flags; /* 0x020E：双倍易伤机会/状态、加密等级、密钥可修改位域。 */
} RefereeRadar_t;

#define REFEREE_INTERACTION_BYTES 112u
typedef struct
{
    uint32_t timestamp_us;
    uint16_t content_id, sender_id, receiver_id;
    uint8_t length;
    uint8_t data[REFEREE_INTERACTION_BYTES]; /* 仅data[0..length)有效；子协议归具体业务。 */
} RefereeInteraction_t;

typedef struct
{
    uint32_t timestamp_us;
    float x_m, y_m;
    uint16_t source_id;
    uint8_t keyboard, target_robot_id; /* 有目标ID时坐标为0；该消息可能重复发送。 */
} RefereeMapCommand_t;

typedef struct
{
    uint32_t received_mask;
    RefereeGame_t game;
    RefereeRobotStatus_t robot_status;
    RefereeHeat_t heat;
    RefereeHurt_t hurt;
    RefereeShoot_t shoot;
    RefereeAmmo_t ammo;
    RefereeResult_t result;
    RefereeHp_t hp;
    RefereeField_t field;
    RefereeWarning_t warning;
    RefereeDart_t dart;
    RefereePosition_t position;
    RefereeBuff_t buff;
    RefereeRfid_t rfid;
    RefereeDartCommand_t dart_command;
    RefereeGroundPosition_t ground_position;
    RefereeRadarMark_t radar_mark;
    RefereeSentry_t sentry;
    RefereeRadar_t radar;
    RefereeInteraction_t interaction;
    RefereeMapCommand_t map_command;
} RefereeOutput_t;

typedef struct
{
    uint32_t frames; /* CRC完整通过的帧，含未知命令。 */
    uint32_t decoded_frames, ignored_frames;
    uint32_t crc_errors, length_errors;
    uint32_t lost_bytes, hal_errors, start_failures, stack_free_words;
} RefereeDiagnostics_t;

/* 调度器前创建空结果队列，不创建任务或启动DMA。 */
int Referee_InitOutput(void);
/* APP静态创建的唯一接收任务；参数指向APP静态const BoardUartId_e；实际串口/波特率归Board与CubeMX。 */
void Referee_Task(void *argument);
/* Peek完整副本；首次成功解码前返回0，未知/坏帧不刷新既有数据。 */
int Referee_GetOutput(RefereeOutput_t *output);
/* 按需读取解析、公共UART与栈诊断；不参与业务控制。 */
void Referee_GetDiagnostics(RefereeDiagnostics_t *diagnostics);

/* 单一发送者调用；将交互头和内容编码为0x0301，成功仅表示Board已接纳。
 * 长度0..112B；sender/receiver是协议地址，频率/身份/业务内容由Service决定。 */
int Referee_SendInteraction(uint16_t sender, uint16_t receiver, uint16_t content_id,
                            const uint8_t *content, uint16_t length);
/* 查询同一裁判端口的DMA完成/错误；未绑定或不支持DMA的端口返回ERROR。 */
UartFrameTxState_e Referee_GetTxState(void);
#endif
