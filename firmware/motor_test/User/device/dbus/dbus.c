/* DBUS字节接收、18B解码和完整输入发布；任务不执行运动。 */
#include "dbus.h"
#include "board/board_uart.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <string.h>

/* 私有接收状态和唯一输出；诊断查询不另存UART计数或逐帧扫描栈。 */
static BoardUartId_e s_dbus_rx_uart = BOARD_UART_COUNT;
static TaskHandle_t s_dbus_task;
static QueueHandle_t s_dbus_queue;
static StaticQueue_t s_dbus_queue_control;

/* Watch 直接展开队列唯一载荷。业务读取走 GetOutput，以取得完整副本。 */
DbusOutput_t g_dbus_latest;

typedef struct
{
    uint32_t frames;
    uint32_t rejected_windows;
} DbusParserDiag_t;

DbusParserDiag_t g_dbus_diag;

typedef struct
{
    uint8_t bytes[DBUS_FRAME_BYTES];
    uint8_t count;
} DbusParser_t;

/* 显式读取小端有符号16位，避免未对齐结构体访问。 */
static int16_t Dbus_ReadI16(const uint8_t *bytes)
{
    uint16_t value = (uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8);
    return value < 32768u ? (int16_t)value : (int16_t)((int32_t)value - 65536);
}

/* 解出四通道、两拨杆与键鼠；全部字段合格才交给调用者。 */
static int Dbus_Decode(const uint8_t *frame, DbusOutput_t *out)
{
    DbusOutput_t value;
    uint8_t i;
    uint16_t wheel;
    memset(&value, 0, sizeof(value));
    value.channel[0] = (int16_t)(((uint16_t)frame[0] | ((uint16_t)(frame[1] & 7u) << 8)) - 1024);
    value.channel[1] = (int16_t)((((uint16_t)frame[1] >> 3) | ((uint16_t)(frame[2] & 63u) << 5)) - 1024);
    value.channel[2] = (int16_t)((((uint16_t)frame[2] >> 6) | ((uint16_t)frame[3] << 2) |
                               ((uint16_t)(frame[4] & 1u) << 10)) - 1024);
    value.channel[3] = (int16_t)((((uint16_t)frame[4] >> 1) | ((uint16_t)(frame[5] & 15u) << 7)) - 1024);
    value.switch_left = (frame[5] >> 6) & 3u;
    value.switch_right = (frame[5] >> 4) & 3u;
    for (i = 0u; i < 4u; ++i)
        if (value.channel[i] < -DBUS_CHANNEL_RANGE || value.channel[i] > DBUS_CHANNEL_RANGE) return 0;
    if (value.switch_left == 0u || value.switch_right == 0u || frame[12] > 1u || frame[13] > 1u) return 0;
    wheel = (uint16_t)frame[16] | ((uint16_t)frame[17] << 8);
    if (wheel > 2047u) return 0;
    value.wheel = (int16_t)((int32_t)wheel - 1024);
    for (i = 0u; i < 3u; ++i) value.mouse[i] = Dbus_ReadI16(&frame[6u + 2u * i]);
    value.mouse_left = frame[12];
    value.mouse_right = frame[13];
    value.keyboard = (uint16_t)frame[14] | ((uint16_t)frame[15] << 8);
    *out = value;
    return 1;
}

/* 跨DMA批次拼18B；非法候选滑动寻找下一帧，不伪称具备CRC检错能力。 */
static int DbusParser_Push(DbusParser_t *parser, uint8_t byte, DbusOutput_t *out)
{
    parser->bytes[parser->count++] = byte;
    if (parser->count < DBUS_FRAME_BYTES) return 0;
    if (Dbus_Decode(parser->bytes, out))
    {
        parser->count = 0u;
        return 1;
    }
    ++g_dbus_diag.rejected_windows;
    memmove(parser->bytes, &parser->bytes[1], DBUS_FRAME_BYTES - 1u);
    parser->count = DBUS_FRAME_BYTES - 1u;
    return 0;
}


/* USART3数据到达唤醒；读取字节、解码、一次发布完整输入，任务不执行运动。 */
void Dbus_Task(void *argument)
{
    uint8_t bytes[64];
    DbusParser_t parser = {{0}, 0u};
    DbusOutput_t output;
    s_dbus_task = xTaskGetCurrentTaskHandle();
    s_dbus_rx_uart = *(const BoardUartId_e *)argument;
    (void)UartRx_Init(s_dbus_rx_uart);
    for (;;)
    {
        uint32_t got, lost, i;
        if (UartRx_Recover(s_dbus_rx_uart)) parser.count = 0u;
        while ((got = UartRx_Drain(s_dbus_rx_uart, bytes, sizeof(bytes), &lost)) != 0u)
        {
            if (lost != 0u)
            {
                parser.count = 0u;
            }
            for (i = 0u; i < got; ++i)
                if (DbusParser_Push(&parser, bytes[i], &output))
                {
                    output.timestamp_us = SystemTimebase_NowUs();
                    output.sequence = ++g_dbus_diag.frames;
                    (void)xQueueOverwrite(s_dbus_queue, &output);
                }
        }
        (void)ulTaskNotifyTake(pdTRUE, UartRx_RecoveryPending(s_dbus_rx_uart) ? pdMS_TO_TICKS(20u) : portMAX_DELAY);
    }
}

/* 调度器前创建结果队列；不创建任务，不武装DMA。 */
int Dbus_InitOutput(void)
{
    if (s_dbus_queue != 0) return 0;
    s_dbus_queue = xQueueCreateStatic(1u, sizeof(g_dbus_latest),
                                      (uint8_t *)&g_dbus_latest, &s_dbus_queue_control);
    return s_dbus_queue != 0;
}

/* 多消费者只读取副本，不取走队列内容。 */
int Dbus_GetOutput(DbusOutput_t *out)
{
    return out != 0 && s_dbus_queue != 0 && xQueuePeek(s_dbus_queue, out, 0u) == pdTRUE;
}

/* 按需组合解析计数、UART诊断和栈水位，不另存聚合副本。 */
void Dbus_GetDiagnostics(DbusDiag_t *out)
{
    UartRxDiag_t rx;
    if (out == 0) return;
    taskENTER_CRITICAL();
    out->frames = g_dbus_diag.frames;
    out->rejected_windows = g_dbus_diag.rejected_windows;
    taskEXIT_CRITICAL();
    UartRx_GetDiagnostics(s_dbus_rx_uart, &rx);
    out->hal_errors = rx.hal_errors;
    out->start_failures = rx.start_failures;
    out->lost_bytes = rx.overrun_bytes + rx.discarded_bytes;
    out->stack_free_words = s_dbus_task ? (uint32_t)uxTaskGetStackHighWaterMark(s_dbus_task) : 0u;
}
