/* 裁判协议收发：下行组帧/解码/发布，上行交互帧封装与提交。 */
#include "referee_link.h"
#include "board/board_uart.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <string.h>

/* 常规链路交互帧最多127B；不实现图传链路的300B载荷。 */
#define REFEREE_FRAME_BYTES 128u
static BoardUartId_e s_referee_port = BOARD_UART_COUNT;
static TaskHandle_t s_referee_task;
static QueueHandle_t s_referee_queue;
static StaticQueue_t s_referee_queue_control;

/* Watch 直接展开队列唯一载荷。业务读取走 GetOutput，以取得完整副本。 */
RefereeOutput_t g_referee_latest;

typedef struct
{
    uint32_t frames, decoded_frames, ignored_frames, crc_errors, length_errors;
} RefereeParserDiag_t;

RefereeParserDiag_t g_referee_diag;

/* 显式小端读取，不使用packed结构体或未对齐指针。 */
static uint16_t ReadU16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

/* 显式读取32位小端位图。 */
static uint32_t ReadU32(const uint8_t *p)
{
    return (uint32_t)ReadU16(p) | ((uint32_t)ReadU16(p + 2) << 16);
}

/* 用补码数值恢复有符号量，不依赖超范围整数转换。 */
static int16_t ReadI16(const uint8_t *p)
{
    uint16_t value = ReadU16(p);
    return (int16_t)(value < 0x8000u ? (int32_t)value : (int32_t)value - 65536);
}

/* 显式组装IEEE754位模式；保留协议float，不借用主机OTA的CRC/布局。 */
static float ReadFloat(const uint8_t *p)
{
    uint32_t bits = ReadU32(p);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/* 厂家CRC8：init=FF，反射多项式8C，无末异或。 */
static uint8_t Crc8(const uint8_t *bytes, uint16_t length)
{
    uint8_t crc = 0xFFu, bit;
    while (length--)
    {
        crc ^= *bytes++;
        for (bit = 0u; bit < 8u; ++bit)
            crc = (uint8_t)((crc >> 1) ^ ((crc & 1u) ? 0x8Cu : 0u));
    }
    return crc;
}

/* 厂家CRC16：init=FFFF，反射多项式8408，无末异或，线上低字节先。 */
static uint16_t Crc16(const uint8_t *bytes, uint16_t length)
{
    uint16_t crc = 0xFFFFu;
    uint8_t bit;
    while (length--)
    {
        crc ^= *bytes++;
        for (bit = 0u; bit < 8u; ++bit)
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1u) ? 0x8408u : 0u));
    }
    return crc;
}

/* 完整CRC帧的固定分发：1已解码、0未支持、-1已知消息长度错误。 */
static int DecodeMessage(uint16_t command, const uint8_t *p, uint16_t length,
                         uint32_t now_us, RefereeOutput_t *out)
{
    uint32_t received;
    switch (command)
    {
    case 0x0001u: /* 比赛状态，11B，1Hz。 */
        if (length != 11u) return -1;
        out->game.type = p[0] & 0x0Fu;
        out->game.progress = p[0] >> 4;
        out->game.stage_remaining_s = ReadU16(p + 1);
        out->game.sync_timestamp = 0u;
        for (uint8_t i = 0u; i < 8u; ++i)
            out->game.sync_timestamp |= (uint64_t)p[3u + i] << (8u * i);
        out->game.timestamp_us = now_us;
        received = REFEREE_RECEIVED_GAME;
        break;
    case 0x0002u: /* 比赛结果，1B，比赛结束触发。 */
        if (length != 1u) return -1;
        out->result.winner = p[0];
        out->result.timestamp_us = now_us;
        received = REFEREE_RECEIVED_RESULT;
        break;
    case 0x0003u: /* 血量与伤害差，20B，3Hz。 */
        if (length != 20u) return -1;
        out->hp.ally_hero_hp = ReadU16(p);
        out->hp.ally_engineer_hp = ReadU16(p + 2);
        out->hp.ally_infantry_3_hp = ReadU16(p + 4);
        out->hp.ally_infantry_4_hp = ReadU16(p + 6);
        out->hp.damage_difference = ReadI16(p + 8);
        out->hp.ally_sentry_hp = ReadU16(p + 10);
        out->hp.ally_outpost_hp = ReadU16(p + 12);
        out->hp.ally_base_hp = ReadU16(p + 14);
        out->hp.enemy_outpost_hp = ReadU16(p + 16);
        out->hp.enemy_base_hp = ReadU16(p + 18);
        out->hp.timestamp_us = now_us;
        received = REFEREE_RECEIVED_HP;
        break;
    case 0x0101u: /* 场地事件，4B，1Hz。 */
        if (length != 4u) return -1;
        out->field.flags = ReadU32(p);
        out->field.timestamp_us = now_us;
        received = REFEREE_RECEIVED_FIELD;
        break;
    case 0x0104u: /* 警告，3B，事件及1Hz重发。 */
        if (length != 3u) return -1;
        out->warning.level = p[0];
        out->warning.robot_id = p[1];
        out->warning.count = p[2];
        out->warning.timestamp_us = now_us;
        received = REFEREE_RECEIVED_WARNING;
        break;
    case 0x0105u: /* 飞镖状态，3B，1Hz。 */
        if (length != 3u) return -1;
        out->dart.remaining_s = p[0];
        out->dart.last_target = ReadU16(p + 1) & 7u;
        out->dart.hit_count = (ReadU16(p + 1) >> 3) & 7u;
        out->dart.selected_target = (ReadU16(p + 1) >> 6) & 7u;
        out->dart.timestamp_us = now_us;
        received = REFEREE_RECEIVED_DART;
        break;
    case 0x0201u: /* V2.0.0机器人性能，17B，10Hz。 */
        if (length != 17u) return -1;
        out->robot_status.robot_id = p[0];
        out->robot_status.level = p[1];
        out->robot_status.hp = ReadU16(p + 2);
        out->robot_status.hp_max = ReadU16(p + 4);
        out->robot_status.cooling_per_s = ReadU16(p + 6);
        out->robot_status.heat_limit = ReadU16(p + 8);
        out->robot_status.chassis_power_limit_w = ReadU16(p + 10);
        out->robot_status.bullet_speed_limit_m_s = ReadFloat(p + 12);
        out->robot_status.power_output_flags = p[16] & 7u;
        out->robot_status.timestamp_us = now_us;
        received = REFEREE_RECEIVED_STATUS;
        break;
    case 0x0202u: /* 缓冲能量/热量，14B，10Hz；前8B是保留位，不是功率。 */
        if (length != 14u) return -1;
        out->heat.buffer_energy_j = ReadU16(p + 8);
        out->heat.heat_17mm = ReadU16(p + 10);
        out->heat.heat_42mm = ReadU16(p + 12);
        out->heat.timestamp_us = now_us;
        received = REFEREE_RECEIVED_HEAT;
        break;
    case 0x0203u: /* 字段表12B/汇总表16B；只解释已定义的x/y/朝向。 */
        if (length != 12u && length != 16u) return -1;
        out->position.x_m = ReadFloat(p);
        out->position.y_m = ReadFloat(p + 4);
        out->position.heading_deg = ReadFloat(p + 8);
        out->position.timestamp_us = now_us;
        received = REFEREE_RECEIVED_POSITION;
        break;
    case 0x0204u: /* 增益与能量门槛位图，8B，3Hz。 */
        if (length != 8u) return -1;
        out->buff.recovery_percent = p[0];
        out->buff.cooling_extra_per_s = ReadU16(p + 1);
        out->buff.defense_percent = p[3];
        out->buff.vulnerability_percent = p[4];
        out->buff.attack_percent = ReadU16(p + 5);
        out->buff.energy_flags = p[7];
        out->buff.timestamp_us = now_us;
        received = REFEREE_RECEIVED_BUFF;
        break;
    case 0x0206u: /* 伤害事件，1B；这里只保留最新一条，不承诺事件历史。 */
        if (length != 1u) return -1;
        out->hurt.armor_id = p[0] & 0x0Fu;
        out->hurt.reason = p[0] >> 4;
        out->hurt.timestamp_us = now_us;
        received = REFEREE_RECEIVED_HURT;
        break;
    case 0x0207u: /* 射击事件，7B。 */
        if (length != 7u) return -1;
        out->shoot.bullet_type = p[0];
        out->shoot.shooter_id = p[1];
        out->shoot.frequency_hz = p[2];
        out->shoot.initial_speed_m_s = ReadFloat(p + 3);
        out->shoot.timestamp_us = now_us;
        received = REFEREE_RECEIVED_SHOOT;
        break;
    case 0x0208u: /* 弹量/金币，8B，10Hz。 */
        if (length != 8u) return -1;
        out->ammo.allowance_17mm = ReadU16(p);
        out->ammo.allowance_42mm = ReadU16(p + 2);
        out->ammo.gold = ReadU16(p + 4);
        out->ammo.fortress_allowance_17mm = ReadU16(p + 6);
        out->ammo.timestamp_us = now_us;
        received = REFEREE_RECEIVED_AMMO;
        break;
    case 0x0209u: /* RFID，5B，3Hz；不丢弃第5字节的6个隧道位。 */
        if (length != 5u) return -1;
        out->rfid.flags = ReadU32(p);
        out->rfid.tunnel_flags = p[4];
        out->rfid.timestamp_us = now_us;
        received = REFEREE_RECEIVED_RFID;
        break;
    case 0x020Au: /* 飞镖选手端指令，6B，3Hz。 */
        if (length != 6u) return -1;
        out->dart_command.opening_status = p[0];
        out->dart_command.target_change_remaining_s = ReadU16(p + 2);
        out->dart_command.launch_command_remaining_s = ReadU16(p + 4);
        out->dart_command.timestamp_us = now_us;
        received = REFEREE_RECEIVED_DART_COMMAND;
        break;
    case 0x020Bu: /* 地面机器人坐标，40B，1Hz；末8B保留。 */
        if (length != 40u) return -1;
        out->ground_position.hero.x_m = ReadFloat(p);
        out->ground_position.hero.y_m = ReadFloat(p + 4);
        out->ground_position.engineer.x_m = ReadFloat(p + 8);
        out->ground_position.engineer.y_m = ReadFloat(p + 12);
        out->ground_position.infantry_3.x_m = ReadFloat(p + 16);
        out->ground_position.infantry_3.y_m = ReadFloat(p + 20);
        out->ground_position.infantry_4.x_m = ReadFloat(p + 24);
        out->ground_position.infantry_4.y_m = ReadFloat(p + 28);
        out->ground_position.timestamp_us = now_us;
        received = REFEREE_RECEIVED_GROUND_POSITION;
        break;
    case 0x020Cu: /* 雷达标记位图，2B，1Hz。 */
        if (length != 2u) return -1;
        out->radar_mark.flags = ReadU16(p);
        out->radar_mark.timestamp_us = now_us;
        received = REFEREE_RECEIVED_RADAR_MARK;
        break;
    case 0x020Du: /* 哨兵决策同步，14B，1Hz。 */
        if (length != 14u) return -1;
        out->sentry.exchange_flags = ReadU32(p);
        out->sentry.posture_flags = ReadU16(p + 4);
        memcpy(out->sentry.posture_remaining_s, p + 6, 3u);
        memcpy(out->sentry.enhanced_remaining_s, p + 10, 3u);
        out->sentry.timestamp_us = now_us;
        received = REFEREE_RECEIVED_SENTRY;
        break;
    case 0x020Eu: /* 雷达决策同步，1B，1Hz。 */
        if (length != 1u) return -1;
        out->radar.flags = p[0];
        out->radar.timestamp_us = now_us;
        received = REFEREE_RECEIVED_RADAR;
        break;
    case 0x0301u: /* 交互头6B+内容0..112B；不代替业务解释子协议。 */
        if (length < 6u || length > 6u + REFEREE_INTERACTION_BYTES) return -1;
        out->interaction.content_id = ReadU16(p);
        out->interaction.sender_id = ReadU16(p + 2);
        out->interaction.receiver_id = ReadU16(p + 4);
        out->interaction.length = (uint8_t)(length - 6u);
        memcpy(out->interaction.data, p + 6, length - 6u);
        out->interaction.timestamp_us = now_us;
        received = REFEREE_RECEIVED_INTERACTION;
        break;
    case 0x0303u: /* 字段表12B/汇总表15B；尾部未定义字节不作解释。 */
        if (length != 12u && length != 15u) return -1;
        out->map_command.x_m = ReadFloat(p);
        out->map_command.y_m = ReadFloat(p + 4);
        out->map_command.keyboard = p[8];
        out->map_command.target_robot_id = p[9];
        out->map_command.source_id = ReadU16(p + 10);
        out->map_command.timestamp_us = now_us;
        received = REFEREE_RECEIVED_MAP_COMMAND;
        break;
    default:
        return 0;
    }
    out->received_mask |= received;
    return 1;
}

/* 逐字节拼帧；坏头/长度/CRC从下一字节重新找A5，支持跨批和连续帧。 */
static void FeedByte(uint8_t byte, uint8_t *frame, uint16_t *count, RefereeOutput_t *output)
{
    frame[(*count)++] = byte;
    while (*count != 0u)
    {
        uint16_t length;
        if (frame[0] != 0xA5u) goto discard_byte;
        if (*count < 5u) return;
        if (Crc8(frame, 4u) != frame[4])
        {
            ++g_referee_diag.crc_errors;
            goto discard_byte;
        }
        length = ReadU16(frame + 1);
        if (length > REFEREE_FRAME_BYTES - 9u)
        {
            ++g_referee_diag.length_errors;
            goto discard_byte;
        }
        length += 9u;
        if (*count < length) return;
        if (Crc16(frame, length - 2u) != ReadU16(frame + length - 2u))
        {
            ++g_referee_diag.crc_errors;
            goto discard_byte;
        }
        ++g_referee_diag.frames;
        {
            int decoded = DecodeMessage(ReadU16(frame + 5), frame + 7, length - 9u,
                                        SystemTimebase_NowUs(), output);
            if (decoded > 0)
            {
                ++g_referee_diag.decoded_frames;
                (void)xQueueOverwrite(s_referee_queue, output);
            }
            else if (decoded == 0) ++g_referee_diag.ignored_frames;
            else ++g_referee_diag.length_errors;
        }
        *count -= length;
        memmove(frame, frame + length, *count);
        continue;
discard_byte:
        --*count;
        memmove(frame, frame + 1, *count);
    }
}

/* UART数据到达才解析；错误或DMA覆盖只清残帧，不刷新已有结果。 */
void Referee_Task(void *argument)
{
    uint8_t bytes[64], frame[REFEREE_FRAME_BYTES];
    uint16_t count = 0u;
    RefereeOutput_t output = {0};
    s_referee_task = xTaskGetCurrentTaskHandle();
    s_referee_port = *(const BoardUartId_e *)argument;
    if (!UartRx_Init(s_referee_port))
    {
        vTaskSuspend(0);
        return;
    }
    for (;;)
    {
        uint32_t got, lost, i;
        if (UartRx_Recover(s_referee_port)) count = 0u;
        while ((got = UartRx_Drain(s_referee_port, bytes, sizeof(bytes), &lost)) != 0u)
        {
            if (lost != 0u) count = 0u;
            for (i = 0u; i < got; ++i)
                FeedByte(bytes[i], frame, &count, &output);
        }
        (void)ulTaskNotifyTake(pdTRUE, UartRx_RecoveryPending(s_referee_port) ? pdMS_TO_TICKS(20u) : portMAX_DELAY);
    }
}

/* 只准备队列；首次合法消息之前不发布假数据。 */
int Referee_InitOutput(void)
{
    if (s_referee_queue != 0) return 0;
    s_referee_queue = xQueueCreateStatic(1u, sizeof(g_referee_latest),
                                         (uint8_t *)&g_referee_latest, &s_referee_queue_control);
    return s_referee_queue != 0;
}

/* 多消费者读取各自副本；每类时间保持其最后一次成功接收的值。 */
int Referee_GetOutput(RefereeOutput_t *output)
{
    return output != 0 && s_referee_queue != 0 && xQueuePeek(s_referee_queue, output, 0u) == pdPASS;
}

/* UART诊断和栈只在查询时取得，不在接收循环扫描或缓存第二份。 */
void Referee_GetDiagnostics(RefereeDiagnostics_t *diagnostics)
{
    UartRxDiag_t rx;
    if (!diagnostics) return;
    taskENTER_CRITICAL();
    diagnostics->frames = g_referee_diag.frames;
    diagnostics->decoded_frames = g_referee_diag.decoded_frames;
    diagnostics->ignored_frames = g_referee_diag.ignored_frames;
    diagnostics->crc_errors = g_referee_diag.crc_errors;
    diagnostics->length_errors = g_referee_diag.length_errors;
    taskEXIT_CRITICAL();
    UartRx_GetDiagnostics(s_referee_port, &rx);
    diagnostics->hal_errors = rx.hal_errors;
    diagnostics->start_failures = rx.start_failures;
    diagnostics->lost_bytes = rx.overrun_bytes + rx.discarded_bytes;
    diagnostics->stack_free_words = s_referee_task ? (uint32_t)uxTaskGetStackHighWaterMark(s_referee_task) : 0u;
}

/* 统一构造裁判交互帧；序号仅在Board接纳后递增，不把忙当作已发送。 */
int Referee_SendInteraction(uint16_t sender, uint16_t receiver, uint16_t content_id,
                            const uint8_t *content, uint16_t length)
{
    static uint8_t sequence;
    uint8_t frame[REFEREE_FRAME_BYTES];
    uint16_t crc, payload = length + 6u, total = length + 15u;
    if (!sender || !receiver || length > REFEREE_INTERACTION_BYTES || (length && !content))
        return 0;
    frame[0] = 0xA5u; frame[1] = (uint8_t)payload; frame[2] = 0u;
    frame[3] = sequence; frame[4] = Crc8(frame, 4u);
    frame[5] = 0x01u; frame[6] = 0x03u;
    frame[7] = (uint8_t)content_id; frame[8] = (uint8_t)(content_id >> 8);
    frame[9] = (uint8_t)sender; frame[10] = (uint8_t)(sender >> 8);
    frame[11] = (uint8_t)receiver; frame[12] = (uint8_t)(receiver >> 8);
    if (length) memcpy(frame + 13, content, length);
    crc = Crc16(frame, total - 2u);
    frame[total - 2u] = (uint8_t)crc; frame[total - 1u] = (uint8_t)(crc >> 8);
    if (!UartFrameTx_Submit(s_referee_port, frame, total)) return 0;
    ++sequence;
    return 1;
}

/* UART事务状态保持由Board所有，不为UI再建发送队列或任务。 */
UartFrameTxState_e Referee_GetTxState(void)
{
    return UartFrameTx_GetState(s_referee_port);
}
