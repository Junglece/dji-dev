/* 2026常规裁判链路的最新数据；只提供信息，不控制执行器。 */
#ifndef REFEREE_H
#define REFEREE_H

#include <stdint.h>

/* 每种消息独立到达；received_mask表示曾收到，是否过期由消费者判断。 */
#define REFEREE_RECEIVED_GAME    (1u << 0)
#define REFEREE_RECEIVED_STATUS  (1u << 1)
#define REFEREE_RECEIVED_HEAT    (1u << 2)
#define REFEREE_RECEIVED_HURT    (1u << 3)
#define REFEREE_RECEIVED_SHOOT   (1u << 4)
#define REFEREE_RECEIVED_AMMO    (1u << 5)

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

typedef struct
{
    uint32_t received_mask;
    RefereeGame_t game;
    RefereeRobotStatus_t robot_status;
    RefereeHeat_t heat;
    RefereeHurt_t hurt;
    RefereeShoot_t shoot;
    RefereeAmmo_t ammo;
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

#endif
