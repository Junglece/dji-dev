/* 本板UART字节收发：DMA进度/恢复、固定通知、唯一TX FIFO及完成结果。 */
#include "board_uart.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <string.h>

/* 实际UART映射只在此处；CubeMX管理波特率、引脚、DMA及中断配置。 */
static UART_HandleTypeDef * const s_uart_handles[BOARD_UART_COUNT] = {&huart1, &huart3, &huart6};

/* 512B在921600 8N1下约5.6ms；容量为2的幂，协议解析在消费者完成。 */
#define UART_RX_BUFFER_BYTES 512u
#define UART_RX_MASK (UART_RX_BUFFER_BYTES - 1u)

typedef struct
{
    /* 唯一接收任务；实际UART由本文件逻辑端口表绑定。 */
    TaskHandle_t private_task;

    /* DMA缓存、ISR写入进度和任务消费进度。 */
    uint8_t private_buffer[UART_RX_BUFFER_BYTES];
    volatile uint32_t private_total;
    volatile uint16_t private_position;
    uint32_t private_read_total;

    /* ISR请求重置；任务重新武装，失败沿用现有重试。 */
    volatile uint32_t private_restart;
    uint32_t private_retry;
    volatile UartRxDiag_t private_diag;
} UartRx_t;

static UartRx_t s_rx_ports[BOARD_UART_COUNT];
/* DMA完成前缓冲不可改写；与UART1主机FIFO完全独立。 */
static uint8_t s_frame_tx_bytes[UART_FRAME_TX_MAX_BYTES];
static volatile UartFrameTxState_e s_frame_tx_state;

/* 逻辑编号只选择本板固定上下文，不动态登记或分配接收端口。 */
static UartRx_t *UartRx_Port(BoardUartId_e id)
{
    return (unsigned)id < BOARD_UART_COUNT ? &s_rx_ports[id] : 0;
}

/* ---- 接收：绑定、恢复、取字节与HAL通知 ---- */

/* HAL回调按硬件句柄找到独立接收上下文。 */
static UartRx_t *UartRx_Find(UART_HandleTypeDef *uart)
{
    uint8_t i;
    for (i = 0u; i < BOARD_UART_COUNT; ++i)
        if (s_rx_ports[i].private_task != 0 && s_uart_handles[i] == uart)
            return &s_rx_ports[i];
    return 0;
}

/* Find只返回已绑定任务的端口；通知不搬运字节。 */
static void UartRx_NotifyFromISR(UartRx_t *port)
{
    BaseType_t woken = pdFALSE;
    (void)vTaskNotifyGiveFromISR(port->private_task, &woken);
    portYIELD_FROM_ISR(woken);
}

/* 接收任务首次进入时建立通知目标、清位置并武装DMA。 */
int UartRx_Init(BoardUartId_e id)
{
    UartRx_t *port = UartRx_Port(id);
    TaskHandle_t task = xTaskGetCurrentTaskHandle();
    if (!port) return 0;
    taskENTER_CRITICAL();
    if (port->private_task && port->private_task != task)
    {
        taskEXIT_CRITICAL();
        return 0;
    }
    port->private_task = task;
    port->private_total = 0u;
    port->private_position = 0u;
    port->private_read_total = 0u;
    port->private_restart = 0u;
    port->private_retry = 1u;
    memset((void *)&port->private_diag, 0, sizeof(port->private_diag));
    taskEXIT_CRITICAL();
    (void)UartRx_Recover(id);
    return 1;
}

/* 仅接收任务调用；错误后清同一条时间轴，武装失败保留重试，不阻塞其他任务。 */
int UartRx_Recover(BoardUartId_e id)
{
    UartRx_t *port = UartRx_Port(id);
    int reset_parser = 0;
    if (port == 0) return 0;
    /* HAL错误可能只结束UART而留下RX DMA忙；先在临界区外同步结束旧接收。 */
    if ((port->private_restart || port->private_retry) &&
        HAL_UART_AbortReceive(s_uart_handles[id]) != HAL_OK)
    {
        ++port->private_diag.start_failures;
        return 0;
    }
    /* 游标复位到HAL武装结束不可被UART/DMA错误ISR插入，避免留下孤立IDLE中断。 */
    taskENTER_CRITICAL();
    if (port->private_restart != 0u)
    {
        port->private_diag.discarded_bytes += port->private_total - port->private_read_total;
        port->private_total = 0u;
        port->private_position = 0u;
        port->private_read_total = 0u;
        port->private_restart = 0u;
        port->private_retry = 1u;
        reset_parser = 1;
    }
    if (port->private_retry != 0u)
    {
        if (port->private_task != 0 &&
            HAL_UARTEx_ReceiveToIdle_DMA(s_uart_handles[id], port->private_buffer, UART_RX_BUFFER_BYTES) == HAL_OK)
            port->private_retry = 0u;
        else
            port->private_diag.start_failures += 1u;
    }
    taskEXIT_CRITICAL();
    return reset_parser;
}

/* 失败期间任务短时等待再重试，正常期间仍无限等待接收通知。 */
int UartRx_RecoveryPending(BoardUartId_e id)
{
    UartRx_t *port = UartRx_Port(id);
    return port != 0 && ((port->private_restart != 0u) || (port->private_retry != 0u));
}

/* 按累计位置取走尚未处理的字节，覆盖损失由lost报告。 */
uint32_t UartRx_Drain(BoardUartId_e id, uint8_t *dst, uint32_t capacity, uint32_t *lost)
{
    UartRx_t *port = UartRx_Port(id);
    uint32_t overrun  = 0u;
    uint32_t total;
    uint32_t available;
    uint32_t index;
    uint32_t first;

    if (lost != 0)
    {
        *lost = 0u;
    }
    if ((port == 0) || (dst == 0) || (capacity == 0u))
    {
        return 0u;
    }

    total     = port->private_total;
    available = total - port->private_read_total;
    if (available > UART_RX_BUFFER_BYTES)
    {
        /* DMA已覆盖最旧的未读字节；报告lost，由消费者丢弃残帧并重新同步。 */
        overrun      = available - UART_RX_BUFFER_BYTES;
        port->private_read_total = total - UART_RX_BUFFER_BYTES;
        available    = UART_RX_BUFFER_BYTES;
    }

    if (available > capacity)
    {
        available = capacity;
    }

    /* 一次最多取一圈：尾部一段，加上绕回起点的一段。 */
    index = port->private_read_total & UART_RX_MASK;
    first = UART_RX_BUFFER_BYTES - index;
    if (first > available) first = available;
    memcpy(dst, &port->private_buffer[index], first);
    memcpy(dst + first, port->private_buffer, available - first);
    port->private_read_total += available;

    if (overrun != 0u)
    {
        port->private_diag.overrun_bytes += overrun;
    }
    if (lost != 0)
    {
        *lost = overrun;
    }

    return available;
}

/* 复制诊断计数，不暴露接收缓冲或可写私有状态。 */
void UartRx_GetDiagnostics(BoardUartId_e id, UartRxDiag_t *out)
{
    UartRx_t *port = UartRx_Port(id);
    if (out == 0) return;
    memset(out, 0, sizeof(*out));
    if (port != 0)
    {
        taskENTER_CRITICAL();
        (void)memcpy(out, (const void *)&port->private_diag, sizeof(*out));
        taskEXIT_CRITICAL();
    }
}

/* HAL接收事件：更新累计进度并通知任务；Size是DMA圈内偏移，不是本次字节数。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    UartRx_t *port = UartRx_Find(huart);
    if (port != 0)
    {
        /* 整圈完成时Size等于缓存长度，按偏移0计算增量。 */
        uint16_t current = (uint16_t)(Size & UART_RX_MASK);
        port->private_total += (uint32_t)((current - port->private_position) & UART_RX_MASK);
        port->private_position = current;
        UartRx_NotifyFromISR(port);
    }
}

/* HAL错误事件：记录错误并请求任务恢复，不在ISR重新武装。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    UartRx_t *port = UartRx_Find(huart);
    /* DMA错误可同时结束TX/RX；普通RX错误不能误报仍在进行的发送。 */
    if (huart == &huart6 && s_frame_tx_state == UART_FRAME_TX_BUSY &&
        huart->gState == HAL_UART_STATE_READY)
        s_frame_tx_state = UART_FRAME_TX_ERROR;
    if (port != 0)
    {
        port->private_diag.hal_errors += 1u;
        port->private_restart = 1u;
        UartRx_NotifyFromISR(port);
    }
}

/* ---- 发送：FIFO、事务完成与唯一硬件发送者 ---- */

#define UART_TX_QUEUE_DEPTH 8u
#define UART_TX_HAL_TIMEOUT_MS 200u

typedef struct
{
    uint32_t completion_id; /* 0=异步项；非0=单一事务等待者的编号 */
    uint16_t length;
    uint8_t bytes[UART_TX_MAX_BYTES];
} UartTxItem_t;

typedef struct
{
    uint32_t id;
    int ok;
} UartTxCompletion_t;

/* 串口绑定与静态字节FIFO。 */
static UART_HandleTypeDef *s_tx_uart;
static StaticQueue_t s_tx_queue_control;
static UartTxItem_t s_tx_storage[UART_TX_QUEUE_DEPTH];
static QueueHandle_t s_tx_queue;
/* 单一事务等待者读取完整结果；编号区分超时项的迟到结果。 */
static StaticQueue_t s_completion_control;
static UartTxCompletion_t s_completion_storage;
static QueueHandle_t s_completion_queue;
static uint32_t s_next_completion_id;
static TaskHandle_t s_tx_task;
volatile UartTxDiag_t g_uart_tx_diag;

/* 调度器前绑定UART并创建静态FIFO/完成结果队列；不创建任务。 */
int UartTx_Init(BoardUartId_e id)
{
    if (s_tx_queue || (unsigned)id >= BOARD_UART_COUNT) return 0;
    s_tx_uart = s_uart_handles[id];
    s_tx_queue = xQueueCreateStatic(UART_TX_QUEUE_DEPTH, sizeof(UartTxItem_t),
                                 (uint8_t *)s_tx_storage, &s_tx_queue_control);
    s_completion_queue = xQueueCreateStatic(1u, sizeof(UartTxCompletion_t),
        (uint8_t *)&s_completion_storage, &s_completion_control);
    return s_tx_queue && s_completion_queue;
}

/* 将调用者缓冲复制进FIFO；函数返回后调用者可立即复用缓冲。 */
static int UartTx_Enqueue(const uint8_t *bytes, uint16_t length, uint32_t wait_ms,
                           uint32_t completion_id)
{
    UartTxItem_t item;
    UBaseType_t queued;
    if (!bytes || length == 0u || length > UART_TX_MAX_BYTES)
    {
        taskENTER_CRITICAL();
        g_uart_tx_diag.dropped_oversize += 1u;
        taskEXIT_CRITICAL();
        return 0;
    }
    if (!s_tx_queue) return 0;
    item.completion_id = completion_id;
    item.length = length;
    memcpy(item.bytes, bytes, length);
    if (xQueueSend(s_tx_queue, &item, pdMS_TO_TICKS(wait_ms)) != pdPASS)
    {
        taskENTER_CRITICAL();
        g_uart_tx_diag.dropped_full += 1u;
        taskEXIT_CRITICAL();
        return 0;
    }
    taskENTER_CRITICAL();
    g_uart_tx_diag.submitted += 1u;
    queued = uxQueueMessagesWaiting(s_tx_queue);
    if (queued > g_uart_tx_diag.max_queued) g_uart_tx_diag.max_queued = queued;
    taskEXIT_CRITICAL();
    return 1;
}

/* 普通字节提交：等待策略由调用者决定。 */
int UartTx_Submit(const uint8_t *bytes, uint16_t length, uint32_t wait_ms)
{
    return UartTx_Enqueue(bytes, length, wait_ms, 0u);
}

/* 单一事务所有者等待本项结果；迟到结果不能冒充本次完成。 */
int UartTx_SubmitAndWait(const uint8_t *bytes, uint16_t length,
                         uint32_t submit_wait_ms, uint32_t timeout_ms)
{
    TickType_t started, elapsed, timeout = pdMS_TO_TICKS(timeout_ms);
    UartTxCompletion_t completion;
    uint32_t id = ++s_next_completion_id;
    if (id == 0u) id = ++s_next_completion_id;
    if (!s_completion_queue) return 0;
    (void)xQueueReceive(s_completion_queue, &completion, 0u);
    if (!UartTx_Enqueue(bytes, length, submit_wait_ms, id)) return 0;
    started = xTaskGetTickCount();
    for (;;)
    {
        elapsed = xTaskGetTickCount() - started;
        if (elapsed >= timeout ||
            xQueueReceive(s_completion_queue, &completion, timeout - elapsed) != pdPASS)
        {
            g_uart_tx_diag.flush_timeouts += 1u;
            return 0;
        }
        if (completion.id == id) return completion.ok;
    }
}

/* 唯一硬件发送者：按FIFO顺序发送，记录HAL结果并通知等待者。 */
void UartTx_Task(void *argument)
{
    UartTxItem_t item;
    (void)argument;
    s_tx_task = xTaskGetCurrentTaskHandle();
    for (;;)
    {
        int ok;
        if (xQueueReceive(s_tx_queue, &item, portMAX_DELAY) != pdPASS) continue;
        ok = HAL_UART_Transmit(s_tx_uart, item.bytes, item.length, UART_TX_HAL_TIMEOUT_MS) == HAL_OK;
        if (ok) g_uart_tx_diag.sent += 1u;
        else g_uart_tx_diag.hal_errors += 1u;
        if (item.completion_id != 0u)
        {
            UartTxCompletion_t completion = {item.completion_id, ok};
            (void)xQueueOverwrite(s_completion_queue, &completion);
        }
    }
}

/* 复制发送计数，栈水位仅在请求诊断时测量。 */
void UartTx_GetDiagnostics(UartTxDiag_t *out)
{
    if (!out) return;
    taskENTER_CRITICAL();
    memcpy(out, (const void *)&g_uart_tx_diag, sizeof(*out));
    taskEXIT_CRITICAL();
    out->task_stack_free_words = s_tx_task ? (uint32_t)uxTaskGetStackHighWaterMark(s_tx_task) : 0u;
}


/* USART6唯一整帧提交者调用；HAL忙/错误不接纳，不增加队列或发送任务。 */
int UartFrameTx_Submit(BoardUartId_e id, const uint8_t *bytes, uint16_t length)
{
    HAL_StatusTypeDef status;
    if (id != BOARD_UART_6 || !bytes || !length || length > sizeof(s_frame_tx_bytes) ||
        s_frame_tx_state == UART_FRAME_TX_BUSY) return 0;
    /* 错误后复用缓冲之前，必须确认旧DMA不再读取它；不在ISR或临界区等待。 */
    if (s_frame_tx_state == UART_FRAME_TX_ERROR && HAL_UART_AbortTransmit(&huart6) != HAL_OK)
        return 0;
    taskENTER_CRITICAL();
    memcpy(s_frame_tx_bytes, bytes, length);
    s_frame_tx_state = UART_FRAME_TX_BUSY;
    status = HAL_UART_Transmit_DMA(&huart6, s_frame_tx_bytes, length);
    if (status != HAL_OK) s_frame_tx_state = UART_FRAME_TX_ERROR;
    taskEXIT_CRITICAL();
    return status == HAL_OK;
}

/* 按逻辑端点取得整帧发送状态，不泄露HAL句柄。 */
UartFrameTxState_e UartFrameTx_GetState(BoardUartId_e id)
{
    return id == BOARD_UART_6 ? s_frame_tx_state : UART_FRAME_TX_ERROR;
}

/* HAL在UART TC后调用；此后才允许覆盖静态发送缓冲。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart6 && s_frame_tx_state == UART_FRAME_TX_BUSY)
        s_frame_tx_state = UART_FRAME_TX_COMPLETE;
}
