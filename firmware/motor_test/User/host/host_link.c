/* 主机接收任务、帧解析和链路诊断；完整请求同步交给host_requests。 */
#include "host_link.h"
#include "host_requests.h"

#include "host_parameters.h"
#include "frame.h"
#include "protocol_ids.h"
#include "system_timebase_1mhz.h"
#include "board/board_uart.h"
#include "host_tx.h"

#include "FreeRTOS.h"
#include "task.h"

#define HOST_LINK_DRAIN_CHUNK        64u
#define HOST_LINK_ROUND_BUDGET_BYTES 512u
#define HOST_LINK_RX_RECOVERY_MS     20u

/* 链路只保存自己产生的计数；公共UART诊断在查询时读取，不重复缓存。 */
typedef struct
{
    uint32_t rx_bytes;
    uint32_t frames_ok;
    uint32_t crc_errors;
    uint32_t length_errors;
    uint32_t frame_timeouts;
    uint32_t unknown_msg_id;
    uint32_t err_state;
    uint32_t rx_responses;
} HostLinkCounters_t;

static BoardUartId_e s_host_rx_uart = BOARD_UART_COUNT; /* 任务启动前无接收绑定。 */
static FrameParser_t s_parser;
static uint32_t s_parser_progress_ms;
volatile HostLinkCounters_t g_host_rx_diag;

/* 帧错误由链路回复；完整帧交给请求处理，链路只累计处理分类。 */
static void HostLink_FeedByte(uint8_t byte)
{
    ProtoFrame_t frame;
    int parsed = FrameParser_Push(&s_parser, byte, &frame);

    if (parsed > 0)
    {
        HostRequestResult_e result;
        g_host_rx_diag.frames_ok += 1u;
        result = HostRequests_Handle(&frame);
        if (result == HOST_REQUEST_RESPONSE_IGNORED)
            g_host_rx_diag.rx_responses += 1u;
        else if (result == HOST_REQUEST_OTA_REJECTED)
            g_host_rx_diag.err_state += 1u;
        else if (result == HOST_REQUEST_UNKNOWN)
            g_host_rx_diag.unknown_msg_id += 1u;
        return;
    }

    if (parsed < 0)
    {
        uint8_t status;

        /* 解析器在任何错误返回时都已按收到的头部填充字段，所以这里能回消息号。 */
        if (parsed == FRAME_ERR_CRC)
        {
            g_host_rx_diag.crc_errors += 1u;
            status = PROTO_STATUS_ERR_CRC16;
        }
        else
        {
            g_host_rx_diag.length_errors += 1u;
            status = PROTO_STATUS_ERR_LENGTH;
        }

        if (PROTO_IS_RESPONSE(frame.msg_id) == 0u)
        {
            (void)HostTx_SubmitTransaction(PROTO_RESPONSE_ID(frame.msg_id), status,
                                           frame.seq, 0u, 0u, 0, 0u);
        }
    }
}

/* 唯一主机接收循环：恢复/取字节/解析，处理到空后等待UART通知。 */
void HostLink_RxTask(void *argument)
{
    uint8_t chunk[HOST_LINK_DRAIN_CHUNK];
    uint32_t budget;
    uint32_t frame_timeout_ms;

    s_host_rx_uart = *(const BoardUartId_e *)argument;
    FrameParser_Init(&s_parser);
    s_parser_progress_ms = SystemTimebase_NowMs();
    (void)UartRx_Init(s_host_rx_uart); /* 武装 DMA + IDLE，并把通知目标设为本任务 */

    for (;;)
    {
        /* 一轮内阈值不变；未取得配置时返回0，不做残帧超时判定。 */
        frame_timeout_ms = HostParameters_GetU32(PROTO_PARAM_HOST_FRAME_TIMEOUT_MS);
        budget = HOST_LINK_ROUND_BUDGET_BYTES;

        /* 一直取到没有新字节才睡，避免每轮只处理一帧导致缓冲写穿。 */
        for (;;)
        {
            uint32_t lost = 0u;
            uint32_t capacity =
                (budget < (uint32_t)HOST_LINK_DRAIN_CHUNK) ? budget : (uint32_t)HOST_LINK_DRAIN_CHUNK;
            uint32_t got;
            uint32_t index;

            if (UartRx_Recover(s_host_rx_uart))
            {
                /* DMA恢复从偏移0开始；丢弃任何旧残帧，不能只依赖丢字节计数。 */
                FrameParser_Init(&s_parser);
                s_parser_progress_ms = SystemTimebase_NowMs();
            }
            if (UartRx_RecoveryPending(s_host_rx_uart))
                break;
            got = UartRx_Drain(s_host_rx_uart, chunk, capacity, &lost);

            if (lost != 0u)
            {
                /* 字节已丢失，先清不完整帧，再解析剩余字节。 */
                FrameParser_Init(&s_parser);
            }
            if (got == 0u)
            {
                break;
            }

            /* 一个伪造的同步字足以让解析器一直等 payload，把后续真实帧当数据吃掉；
             * 残帧超过阈值就丢掉重新对齐。 */
            {
                uint32_t now = SystemTimebase_NowMs();

                if ((frame_timeout_ms != 0u) && (s_parser.count != 0u) &&
                    ((now - s_parser_progress_ms) >= frame_timeout_ms))
                {
                    FrameParser_Init(&s_parser);
                    g_host_rx_diag.frame_timeouts += 1u;
                }
                s_parser_progress_ms = now;
            }

            /* 解析可能同步查询状态；先记接收量，让本批查询看见自己的字节。 */
            g_host_rx_diag.rx_bytes += got;

            for (index = 0u; index < got; ++index)
            {
                HostLink_FeedByte(chunk[index]);
            }

            budget -= got;
            if (budget == 0u)
            {
                /* 一轮预算用尽且可能还有数据：让低优先级任务跑一拍再继续，
                 * 避免线路被噪声占满时把 System_Task 饿死。 */
                vTaskDelay(1);
                budget = HOST_LINK_ROUND_BUDGET_BYTES;
            }
        }

        (void)ulTaskNotifyTake(pdTRUE, UartRx_RecoveryPending(s_host_rx_uart)
                                          ? pdMS_TO_TICKS(HOST_LINK_RX_RECOVERY_MS)
                                          : portMAX_DELAY);
    }
}

/* 复制帧计数并汇总公共UART诊断，不改变控制或设备状态。 */
void HostLink_GetDiagnostics(HostLinkDiag_t *out)
{
    UartRxDiag_t rx;
    UartTxDiag_t tx;

    if (out == 0)
    {
        return;
    }

    UartRx_GetDiagnostics(s_host_rx_uart, &rx);
    UartTx_GetDiagnostics(&tx);

    taskENTER_CRITICAL();
    out->rx_bytes = g_host_rx_diag.rx_bytes;
    out->frames_ok = g_host_rx_diag.frames_ok;
    out->crc_errors = g_host_rx_diag.crc_errors;
    out->length_errors = g_host_rx_diag.length_errors;
    out->frame_timeouts = g_host_rx_diag.frame_timeouts;
    out->unknown_msg_id = g_host_rx_diag.unknown_msg_id;
    out->err_state = g_host_rx_diag.err_state;
    out->rx_responses = g_host_rx_diag.rx_responses;
    taskEXIT_CRITICAL();

    out->rx_hal_errors = rx.hal_errors;
    out->rx_start_failures = rx.start_failures;
    out->rx_lost_bytes = rx.overrun_bytes + rx.discarded_bytes;
    out->tx_submitted = tx.submitted;
    out->tx_sent = tx.sent;
    out->tx_dropped = tx.dropped_full + tx.dropped_oversize + HostTx_GetRejectedCount();
    out->tx_task_stack_free_words = tx.task_stack_free_words;

    /* 状态查询在Host RX中调用，读取当前调用任务的栈水位。 */
    out->task_stack_free_words = (uint32_t)uxTaskGetStackHighWaterMark(0);
}
