#include "uart_tx_service.h"

#include <string.h>

#include "config_service.h"
#include "frame.h"
#include "protocol_ids.h"
#include "usart.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

/* 发送截止时间很宽（主机等响应 3000ms），所以发送任务低于接收任务：晚几十微秒
 * 发出去没有后果，但接收端停下就会丢字节。两个都低于控制任务（ADR-005）。 */
#define UART_TX_SERVICE_TASK_STACK_WORDS 512u
#define UART_TX_SERVICE_TASK_PRIORITY    (tskIDLE_PRIORITY + 4u)
#define UART_TX_SERVICE_QUEUE_DEPTH      8u
#define UART_TX_SERVICE_HAL_TIMEOUT_MS   200u

/* 队满时的提交等待是 RAM 参数（PROTO_PARAM_UART_TX_SUBMIT_WAIT_MS，默认 10ms 与
 * 合法区间、取值理由都在 config_service.c 的默认值表旁边）。0 表示不等待、直接丢弃。 */

typedef struct
{
    uint16_t length;
    uint8_t  flush;     /* 非 0：发完由发送任务放行等待者（ENTER_UPGRADE） */
    uint8_t  reserved;  /* 显式清零，不把填充字节留给队列 */
    uint8_t  bytes[UART_TX_SERVICE_MAX_FRAME_BYTES];
} UartTxItem_t;

static UartTxItem_t      s_queue_storage[UART_TX_SERVICE_QUEUE_DEPTH];
static StaticQueue_t     s_queue_control;
static QueueHandle_t     s_queue;

static StaticSemaphore_t s_flush_control;
static SemaphoreHandle_t s_flush_signal;

static StaticTask_t      s_task_control;
static StackType_t       s_task_stack[UART_TX_SERVICE_TASK_STACK_WORDS];
static TaskHandle_t      s_task;

static volatile UartTxServiceDiag_t s_diag;

/* payload 上限：Frame_Build 自己也会按 PROTO_MAX_PAYLOAD 拒绝，这里先按队列项容量截断。 */
#define UART_TX_SERVICE_MAX_PAYLOAD \
    (UART_TX_SERVICE_MAX_FRAME_BYTES - PROTO_HEADER_BYTES - PROTO_CRC_BYTES)

static int UartTxService_Submit(uint8_t msg_id, uint8_t status, uint16_t seq,
                                uint32_t op_id, uint32_t value,
                                const uint8_t *payload, uint16_t length, int flush)
{
    UartTxItem_t item;
    uint16_t     total;
    UBaseType_t  queued;

    if ((s_queue == 0) || (length > UART_TX_SERVICE_MAX_PAYLOAD))
    {
        s_diag.dropped_oversize += 1u;
        return 0;
    }

    /* 只写要发出去的 total 字节；帧头、payload、CRC 由 Frame_Build 连续写满。 */
    total = Frame_Build(item.bytes, msg_id, status, seq, op_id, value, payload, length);
    if (total == 0u)
    {
        s_diag.dropped_oversize += 1u;
        return 0;
    }
    item.length   = total;
    item.flush    = (uint8_t)(flush != 0);
    item.reserved = 0u;

    if (xQueueSend(s_queue, &item,
                   pdMS_TO_TICKS(ConfigService_GetU32(PROTO_PARAM_UART_TX_SUBMIT_WAIT_MS))) != pdPASS)
    {
        s_diag.dropped_full += 1u;
        return 0;
    }

    s_diag.submitted += 1u;
    queued = uxQueueMessagesWaiting(s_queue);
    if (queued > s_diag.max_queued)
    {
        s_diag.max_queued = queued;
    }
    return 1;
}

int UartTxService_SubmitTransaction(uint8_t msg_id, uint8_t status, uint16_t seq,
                                    uint32_t op_id, uint32_t value,
                                    const uint8_t *payload, uint16_t length)
{
    return UartTxService_Submit(msg_id, status, seq, op_id, value, payload, length, 0);
}

int UartTxService_SubmitAndFlush(uint8_t msg_id, uint8_t status, uint16_t seq,
                                 uint32_t op_id, uint32_t value,
                                 const uint8_t *payload, uint16_t length,
                                 uint32_t timeout_ms)
{
    if (UartTxService_Submit(msg_id, status, seq, op_id, value, payload, length, 1) == 0)
    {
        return 0;
    }
    /* 只由 flush 帧放行，所以这里不存在上一次遗留的放行被误当成自己的。 */
    if (xSemaphoreTake(s_flush_signal, pdMS_TO_TICKS(timeout_ms)) != pdPASS)
    {
        s_diag.flush_timeouts += 1u;
        return 0;
    }
    return 1;
}

static void UartTxTask(void *argument)
{
    (void)argument;
    s_task = xTaskGetCurrentTaskHandle();

    for (;;)
    {
        UartTxItem_t item;

        if (xQueueReceive(s_queue, &item, portMAX_DELAY) != pdPASS)
        {
            continue;
        }

        if (HAL_UART_Transmit(&huart7, item.bytes, item.length, UART_TX_SERVICE_HAL_TIMEOUT_MS) != HAL_OK)
        {
            s_diag.hal_errors += 1u;
        }
        else
        {
            s_diag.sent += 1u;
        }

        if (item.flush != 0u)
        {
            (void)xSemaphoreGive(s_flush_signal);
        }
    }
}

int UartTxService_CreateTask(void)
{
    if (s_task != 0)
    {
        return 0;
    }

    (void)memset((void *)&s_diag, 0, sizeof(s_diag));

    s_queue = xQueueCreateStatic(UART_TX_SERVICE_QUEUE_DEPTH,
                                 sizeof(UartTxItem_t),
                                 (uint8_t *)s_queue_storage,
                                 &s_queue_control);
    s_flush_signal = xSemaphoreCreateBinaryStatic(&s_flush_control);
    if ((s_queue == 0) || (s_flush_signal == 0))
    {
        return 0;
    }

    s_task = xTaskCreateStatic(UartTxTask,
                              "UartTx",
                              UART_TX_SERVICE_TASK_STACK_WORDS,
                              0,
                              UART_TX_SERVICE_TASK_PRIORITY,
                              s_task_stack,
                              &s_task_control);
    return (s_task != 0) ? 1 : 0;
}

void UartTxService_GetDiagnostics(UartTxServiceDiag_t *out)
{
    if (out != 0)
    {
        taskENTER_CRITICAL();
        (void)memcpy(out, (const void *)&s_diag, sizeof(*out));
        taskEXIT_CRITICAL();

        out->task_stack_free_words = (s_task != 0)
            ? (uint32_t)uxTaskGetStackHighWaterMark(s_task) : 0u;
    }
}
