/* 常规裁判UART接收、CRC组帧、六类数据解码及最新结果发布。 */
#include "referee.h"
#include "board/board_uart.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <string.h>

/* 常规链路交互帧最多127B；不实现图传链路的300B载荷。 */
#define REFEREE_FRAME_BYTES 128u
static BoardUartId_e s_uart = BOARD_UART_COUNT;
static TaskHandle_t s_task;
static QueueHandle_t s_output_queue;
static StaticQueue_t s_output_control;
static uint8_t s_output_storage[sizeof(RefereeOutput_t)];
static struct
{
    uint32_t frames, decoded_frames, ignored_frames, crc_errors, length_errors;
} s_diagnostics;

/* 显式小端读取，不使用packed结构体或未对齐指针。 */
static uint16_t ReadU16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

/* 显式组装IEEE754位模式；保留协议float，不借用主机OTA的CRC/布局。 */
static float ReadFloat(const uint8_t *p)
{
    uint32_t bits = (uint32_t)ReadU16(p) | ((uint32_t)ReadU16(p + 2) << 16);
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
            ++s_diagnostics.crc_errors;
            goto discard_byte;
        }
        length = ReadU16(frame + 1);
        if (length > REFEREE_FRAME_BYTES - 9u)
        {
            ++s_diagnostics.length_errors;
            goto discard_byte;
        }
        length += 9u;
        if (*count < length) return;
        if (Crc16(frame, length - 2u) != ReadU16(frame + length - 2u))
        {
            ++s_diagnostics.crc_errors;
            goto discard_byte;
        }
        ++s_diagnostics.frames;
        {
            int decoded = DecodeMessage(ReadU16(frame + 5), frame + 7, length - 9u,
                                        SystemTimebase_NowUs(), output);
            if (decoded > 0)
            {
                ++s_diagnostics.decoded_frames;
                (void)xQueueOverwrite(s_output_queue, output);
            }
            else if (decoded == 0) ++s_diagnostics.ignored_frames;
            else ++s_diagnostics.length_errors;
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
    s_task = xTaskGetCurrentTaskHandle();
    s_uart = *(const BoardUartId_e *)argument;
    if (!UartRx_Init(s_uart))
    {
        vTaskSuspend(0);
        return;
    }
    for (;;)
    {
        uint32_t got, lost, i;
        if (UartRx_Recover(s_uart)) count = 0u;
        while ((got = UartRx_Drain(s_uart, bytes, sizeof(bytes), &lost)) != 0u)
        {
            if (lost != 0u) count = 0u;
            for (i = 0u; i < got; ++i)
                FeedByte(bytes[i], frame, &count, &output);
        }
        (void)ulTaskNotifyTake(pdTRUE, UartRx_RecoveryPending(s_uart) ? pdMS_TO_TICKS(20u) : portMAX_DELAY);
    }
}

/* 只准备队列；首次合法消息之前不发布假数据。 */
int Referee_InitOutput(void)
{
    if (s_output_queue != 0) return 0;
    s_output_queue = xQueueCreateStatic(1u, sizeof(RefereeOutput_t), s_output_storage, &s_output_control);
    return s_output_queue != 0;
}

/* 多消费者读取各自副本；每类时间保持其最后一次成功接收的值。 */
int Referee_GetOutput(RefereeOutput_t *output)
{
    return output != 0 && s_output_queue != 0 && xQueuePeek(s_output_queue, output, 0u) == pdPASS;
}

/* UART诊断和栈只在查询时取得，不在接收循环扫描或缓存第二份。 */
void Referee_GetDiagnostics(RefereeDiagnostics_t *diagnostics)
{
    UartRxDiag_t rx;
    if (!diagnostics) return;
    taskENTER_CRITICAL();
    diagnostics->frames = s_diagnostics.frames;
    diagnostics->decoded_frames = s_diagnostics.decoded_frames;
    diagnostics->ignored_frames = s_diagnostics.ignored_frames;
    diagnostics->crc_errors = s_diagnostics.crc_errors;
    diagnostics->length_errors = s_diagnostics.length_errors;
    taskEXIT_CRITICAL();
    UartRx_GetDiagnostics(s_uart, &rx);
    diagnostics->hal_errors = rx.hal_errors;
    diagnostics->start_failures = rx.start_failures;
    diagnostics->lost_bytes = rx.overrun_bytes + rx.discarded_bytes;
    diagnostics->stack_free_words = s_task ? (uint32_t)uxTaskGetStackHighWaterMark(s_task) : 0u;
}
