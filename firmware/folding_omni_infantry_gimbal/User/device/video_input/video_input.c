/* 图传输入：字节流→同步/CRC→字段解码→按键边沿→完整结果发布。 */
#include "video_input.h"
#include "board/board_uart.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include <string.h>

typedef struct
{
    uint8_t bytes[21], used, baseline_valid;
    uint16_t previous_keys, press_count[16];
    uint32_t last_frame_us, last_byte_us;
} VideoInputParser_t;
static BoardUartId_e s_video_port = BOARD_UART_COUNT;
static TaskHandle_t s_video_task;
static QueueHandle_t s_video_queue;
static StaticQueue_t s_video_queue_control;
VideoInputOutput_t g_video_latest;
struct { uint32_t frames, crc_errors, field_errors; } g_video_diag;

/* 小端16位。 */
static uint16_t Read16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* 显式还原有符号鼠标值，避免依赖超范围无符号转有符号行为。 */
static int16_t Signed16(const uint8_t *p)
{
    uint16_t value = Read16(p);
    return (int16_t)(value <= 32767u ? (int32_t)value : (int32_t)value - 65536);
}

/* 按协议低位在前提取跨字节字段。 */
static uint16_t Bits(const uint8_t *p, unsigned offset, unsigned count)
{
    uint16_t value = 0u;
    unsigned i;
    for (i = 0u; i < count; ++i)
        value |= (uint16_t)(((p[(offset + i) / 8u] >> ((offset + i) % 8u)) & 1u) << i);
    return value;
}

/* 字节0..18：反射CRC16，初值FFFF、多项式8408、无最终异或；尾码小端。 */
static uint16_t Checksum(const uint8_t *p)
{
    uint16_t crc = 0xffffu;
    unsigned i, bit;
    for (i = 0u; i < 19u; ++i)
    {
        crc ^= p[i];
        for (bit = 0u; bit < 8u; ++bit)
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1u) ? 0x8408u : 0u));
    }
    return crc;
}

/* 拒绝当前候选首字节，保留后续可能的同步头。 */
static void DropFirst(VideoInputParser_t *parser)
{
    --parser->used;
    memmove(parser->bytes, parser->bytes + 1u, parser->used);
}

/* 初始化协议私有状态。 */
static void VideoInputParser_Init(VideoInputParser_t *parser)
{
    if (parser != 0) memset(parser, 0, sizeof(*parser));
}

/* 错误恢复不丢掉已发生但应用尚未读取的按键。 */
static void VideoInputParser_Reset(VideoInputParser_t *parser)
{
    if (parser == 0) return;
    parser->used = 0u;
    parser->baseline_valid = 0u;
}

/* 解码合法范围；调用者通过CRC之后才到这里。 */
static int Decode(const uint8_t *p, VideoInputOutput_t *out)
{
    unsigned i;
    for (i = 0u; i < 5u; ++i)
    {
        uint16_t raw = Bits(p, i < 4u ? 16u + i * 11u : 65u, 11u);
        if (raw < 364u || raw > 1684u) return 0;
        if (i < 4u) out->channel[i] = (int16_t)((int32_t)raw - 1024);
        else out->wheel = (int16_t)((int32_t)raw - 1024);
    }
    out->switch_position = (uint8_t)Bits(p, 60u, 2u);
    if (out->switch_position > 2u) return 0;
    out->pause = (uint8_t)Bits(p, 62u, 1u);
    out->custom_left = (uint8_t)Bits(p, 63u, 1u);
    out->custom_right = (uint8_t)Bits(p, 64u, 1u);
    out->trigger = (uint8_t)Bits(p, 76u, 1u);
    for (i = 0u; i < 3u; ++i)
    {
        if (Bits(p, 128u + i * 2u, 2u) > 1u) return 0;
        out->mouse[i] = Signed16(p + 10u + i * 2u);
    }
    out->mouse_left = (uint8_t)Bits(p, 128u, 2u);
    out->mouse_right = (uint8_t)Bits(p, 130u, 2u);
    out->mouse_middle = (uint8_t)Bits(p, 132u, 2u);
    out->keyboard = Read16(p + 17u);
    return 1;
}

/* 字节流长度固定；帧头/CRC错误后逐字节滑动重同步。 */
static int VideoInputParser_Push(VideoInputParser_t *parser, uint8_t byte,
                         uint32_t now_us, VideoInputOutput_t *out)
{
    VideoInputOutput_t next;
    unsigned i;
    uint16_t pressed;
    if (parser == 0 || out == 0) return 0;
    if ((uint32_t)(now_us - parser->last_byte_us) >= VIDEO_INPUT_TIMEOUT_US)
        parser->used = 0u;
    if ((uint32_t)(now_us - parser->last_frame_us) >= VIDEO_INPUT_TIMEOUT_US)
        parser->baseline_valid = 0u;
    parser->last_byte_us = now_us;
    parser->bytes[parser->used++] = byte;
    while (parser->used && parser->bytes[0] != 0xa9u) DropFirst(parser);
    if (parser->used >= 2u && parser->bytes[1] != 0x53u)
    {
        DropFirst(parser);
        while (parser->used && parser->bytes[0] != 0xa9u) DropFirst(parser);
    }
    if (parser->used < 21u) return 0;
    if (Checksum(parser->bytes) != Read16(parser->bytes + 19u))
    {
        DropFirst(parser);
        return -1;
    }
    memset(&next, 0, sizeof(next));
    if (!Decode(parser->bytes, &next))
    {
        DropFirst(parser);
        return -2;
    }
    pressed = parser->baseline_valid ? (uint16_t)(next.keyboard & (uint16_t)~parser->previous_keys) : 0u;
    for (i = 0u; i < 16u; ++i)
    {
        if (pressed & ((uint16_t)1u << i)) ++parser->press_count[i];
        next.press_count[i] = parser->press_count[i];
    }
    parser->previous_keys = next.keyboard;
    parser->baseline_valid = 1u;
    parser->last_frame_us = now_us;
    parser->used = 0u;
    next.timestamp_us = now_us;
    *out = next;
    return 1;
}

/* 数据到达时消费；每轮最多512B，错误清残帧/按键基线但不清已记录的按下次数。 */
void VideoInput_Task(void *argument)
{
    uint8_t bytes[64];
    VideoInputParser_t parser;
    VideoInputOutput_t output;
    VideoInputParser_Init(&parser);
    s_video_task = xTaskGetCurrentTaskHandle();
    s_video_port = *(const BoardUartId_e *)argument;
    if (!UartRx_Init(s_video_port))
    {
        vTaskSuspend(0);
        return;
    }
    for (;;)
    {
        uint32_t budget = 512u, got, lost, i;
        if (UartRx_Recover(s_video_port)) VideoInputParser_Reset(&parser);
        while (budget)
        {
            got = UartRx_Drain(s_video_port, bytes, budget < sizeof(bytes) ? budget : sizeof(bytes), &lost);
            if (lost) VideoInputParser_Reset(&parser);
            if (!got) break;
            budget -= got;
            for (i = 0u; i < got; ++i)
            {
                int result = VideoInputParser_Push(&parser, bytes[i], SystemTimebase_NowUs(), &output);
                if (result == 1)
                {
                    ++g_video_diag.frames;
                    (void)xQueueOverwrite(s_video_queue, &output);
                }
                else if (result == -1) ++g_video_diag.crc_errors;
                else if (result == -2) ++g_video_diag.field_errors;
            }
        }
        (void)ulTaskNotifyTake(pdTRUE, !budget ? 0u :
            UartRx_RecoveryPending(s_video_port) ? pdMS_TO_TICKS(20u) : portMAX_DELAY);
    }
}

/* 只建立结果对象，不发布假输入。 */
int VideoInput_InitOutput(void)
{
    if (s_video_queue) return 0;
    s_video_queue = xQueueCreateStatic(1u, sizeof(g_video_latest),
                                       (uint8_t *)&g_video_latest, &s_video_queue_control);
    return s_video_queue != 0;
}

/* 多消费者各取副本，不取走或续期。 */
int VideoInput_GetOutput(VideoInputOutput_t *out)
{
    return out && s_video_queue && xQueuePeek(s_video_queue, out, 0u) == pdPASS;
}

/* 协议计数归设备，DMA错误归Board；查询时组合，不缓存重复诊断。 */
void VideoInput_GetDiagnostics(VideoInputDiag_t *out)
{
    UartRxDiag_t rx;
    if (!out) return;
    taskENTER_CRITICAL();
    out->frames = g_video_diag.frames;
    out->crc_errors = g_video_diag.crc_errors;
    out->field_errors = g_video_diag.field_errors;
    taskEXIT_CRITICAL();
    UartRx_GetDiagnostics(s_video_port, &rx);
    out->lost_bytes = rx.overrun_bytes + rx.discarded_bytes;
    out->hal_errors = rx.hal_errors;
    out->start_failures = rx.start_failures;
    out->stack_free_words = s_video_task ? (uint32_t)uxTaskGetStackHighWaterMark(s_video_task) : 0u;
}
