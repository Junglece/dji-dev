/* 本板CAN硬件、按bus/ID的最新帧及唯一发送循环；不解释设备协议。 */
#include "board_can.h"
#include "can.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <string.h>

/* 每路固定容量；所有队列在调度器前创建，ISR只认领已有条目。 */
#define CAN_PORT_RX_SLOTS 24u
/* CAN1需要六类裁判转发ID；CAN2四轮仍只占原命令组。 */
#define CAN_PORT_TX_SLOTS 18u

/* RX/TX均为同一种长度1槽；数组分开，容量及版本仍各自独立。 */
typedef struct
{
    StaticQueue_t queue_control;
    uint8_t storage[sizeof(CanFrame_t)];
    QueueHandle_t queue;
    uint32_t sequence;
    uint16_t id;
    uint8_t used;
} CanPortSlot_t;

/* 端口计数由ISR和任务更新，查询时在短临界区复制。 */
typedef struct
{
    uint32_t rx_isr_frames; /* ISR 里从 FIFO 取走的帧数（含被丢弃的） */
    uint32_t rx_route_hits; /* 命中 Bus/ID 并写入队列的帧数 */
    uint32_t rx_ignored;    /* 接收容量耗尽，或 IDE/RTR/DLC 非法 */
    uint32_t rx_slot_full;  /* 新ID超过静态接收容量 */
    uint32_t rx_overwrites; /* 已有ID的最新帧被替换 */
    uint32_t rx_fifo_full;
    uint32_t rx_fifo_overrun;
    uint32_t tx_submitted;
    uint32_t tx_overwrites; /* 上一帧还没发出去就被新值覆盖的次数 */
    uint32_t tx_sent;
    uint32_t tx_hal_busy;
    uint32_t tx_slot_full; /* 不同 ID 超过固定槽数，拒绝新 ID */
    uint32_t hal_errors;
    uint32_t last_hal_error;
    uint32_t start_failures;
    uint32_t last_ignored_frame; /* StdId(bit0..10) | DLC(bit16..19) | IDE(bit24) | RTR(bit25) */
    uint8_t started;
} CanPortDiag_t;

typedef struct
{
    CAN_HandleTypeDef *handle;
    uint8_t bus;
    uint32_t filter_bank;
    CanPortSlot_t rx[CAN_PORT_RX_SLOTS];
    CanPortSlot_t tx[CAN_PORT_TX_SLOTS];
    uint8_t tx_next_slot;
    volatile uint8_t discard_tx; /* Bus-Off 后由发送任务丢弃积压帧。 */
    volatile CanPortDiag_t diag;
    TaskHandle_t tx_task;
} CanPort_t;

/* 两路各自保存ID与队列，共用一个发送任务。 */
static CanPort_t s_ports[CAN_BUS_COUNT];

/* ---- 私有端口：初始化、最新值收发与诊断 ---- */

/* ISR只通知发送任务，不唤醒接收消费者。 */
static void CanPort_NotifyFromISR(TaskHandle_t task)
{
    BaseType_t woken = pdFALSE;
    if (task)
    {
        vTaskNotifyGiveFromISR(task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* 调度器前创建全部长度1静态队列；接收新ID不会申请内存。 */
static int CanPort_Init(CanPort_t *port, CAN_HandleTypeDef *handle, uint8_t bus, uint32_t filter_bank)
{
    uint32_t i;
    memset(port, 0, sizeof(*port));
    port->handle = handle;
    port->bus = bus;
    port->filter_bank = filter_bank;
    for (i = 0u; i < CAN_PORT_RX_SLOTS; ++i)
    {
        CanPortSlot_t *slot = &port->rx[i];
        slot->queue = xQueueCreateStatic(1u, sizeof(CanFrame_t), slot->storage, &slot->queue_control);
    }
    for (i = 0u; i < CAN_PORT_TX_SLOTS; ++i)
    {
        CanPortSlot_t *slot = &port->tx[i];
        slot->queue = xQueueCreateStatic(1u, sizeof(CanFrame_t), slot->storage, &slot->queue_control);
    }
    return 1;
}

/* 唯一发送任务入口启动硬件；掩码为0的滤波器允许接收全部ID。 */
static int CanPort_Start(CanPort_t *port)
{
    CAN_FilterTypeDef filter;
    uint32_t it;

    /* 全通滤波器：掩码全 0 = 任何 ID 都收。bxCAN不安装滤波器就不能接收。 */
    (void)memset(&filter, 0, sizeof(filter));
    filter.FilterBank = port->filter_bank;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0u;
    filter.FilterIdLow = 0u;
    filter.FilterMaskIdHigh = 0u;
    filter.FilterMaskIdLow = 0u;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14u; /* bxCAN 共享分界：bank 0..13 / 14..27 */

    it = CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_FULL | CAN_IT_RX_FIFO0_OVERRUN |
         CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE | CAN_IT_BUSOFF |
         CAN_IT_LAST_ERROR_CODE | CAN_IT_ERROR;

    if ((HAL_CAN_ConfigFilter(port->handle, &filter) != HAL_OK) || (HAL_CAN_Start(port->handle) != HAL_OK) ||
        (HAL_CAN_ActivateNotification(port->handle, it) != HAL_OK))
    {
        port->diag.start_failures += 1u;
        port->diag.last_hal_error = HAL_CAN_GetError(port->handle);
        port->diag.started = 0u;
        return 0;
    }
    port->diag.started = 1u;
    return 1;
}

/* ISR查已有ID，否则认领预建队列；条目不回收，已有ID不受满表影响。 */
static CanPortSlot_t *CanPort_FindRx(CanPort_t *port, uint16_t id)
{
    uint32_t i;
    CanPortSlot_t *free_slot = 0;
    for (i = 0u; i < CAN_PORT_RX_SLOTS; ++i)
    {
        CanPortSlot_t *slot = &port->rx[i];
        if (slot->used && slot->id == id)
            return slot;
        if (!slot->used && !free_slot)
            free_slot = slot;
    }
    if (free_slot)
    {
        free_slot->id = id;
        free_slot->used = 1u;
    }
    return free_slot;
}

/* 读取完整副本；临界区保证查表时不被新ID认领打断。 */
static int CanPort_ReadLatest(CanPort_t *port, uint16_t id, CanFrame_t *out)
{
    uint32_t i;
    int result = 0;
    if (!port || !out || id > 0x7FFu)
        return 0;
    taskENTER_CRITICAL();
    for (i = 0u; i < CAN_PORT_RX_SLOTS; ++i)
        if (port->rx[i].used && port->rx[i].id == id)
        {
            result = xQueuePeek(port->rx[i].queue, out, 0u) == pdTRUE;
            break;
        }
    taskEXIT_CRITICAL();
    return result;
}

/* 发布发送队列并通知TX；同ID写入替换旧值，异ID各占一个条目。 */
static int CanPort_SubmitLatest(CanPort_t *port, CanFrame_t *frame)
{
    uint32_t i;
    CanPortSlot_t *slot = 0, *free_slot = 0;
    taskENTER_CRITICAL();
    if (port->discard_tx || (port->handle->Instance->ESR & CAN_ESR_BOFF))
    {
        taskEXIT_CRITICAL();
        return 0;
    }
    for (i = 0u; i < CAN_PORT_TX_SLOTS; ++i)
    {
        CanPortSlot_t *candidate = &port->tx[i];
        if (candidate->used && candidate->id == frame->std_id)
            slot = candidate;
        if (!candidate->used && !free_slot)
            free_slot = candidate;
    }
    if (!slot)
        slot = free_slot;
    if (!slot)
    {
        ++port->diag.tx_slot_full;
        taskEXIT_CRITICAL();
        return 0;
    }
    slot->used = 1u;
    slot->id = frame->std_id;
    if (uxQueueMessagesWaiting(slot->queue))
        ++port->diag.tx_overwrites;
    frame->sequence = ++slot->sequence;
    xQueueOverwrite(slot->queue, frame);
    ++port->diag.tx_submitted;
    taskEXIT_CRITICAL();
    if (port->tx_task)
        xTaskNotifyGive(port->tx_task);
    return 1;
}

/* 先Peek再交HAL；只移走已发送版本，保留HAL调用期间到达的新值。 */
static int CanPort_TrySendLatest(CanPort_t *port)
{
    CAN_TxHeaderTypeDef header;
    CanFrame_t frame;
    uint32_t mailbox, index, offset;
    if (!port->diag.started)
        return 0;
    if (port->discard_tx)
    {
        /* 清理期间拒绝入队，无需长时间屏蔽中断。 */
        for (index = 0u; index < CAN_PORT_TX_SLOTS; ++index)
            (void)xQueueReceive(port->tx[index].queue, &frame, 0u);
        port->discard_tx = 0u;
        return 0;
    }
    taskENTER_CRITICAL();
    for (offset = 0u; offset < CAN_PORT_TX_SLOTS; ++offset)
    {
        index = (port->tx_next_slot + offset) % CAN_PORT_TX_SLOTS;
        if (xQueuePeek(port->tx[index].queue, &frame, 0u) == pdTRUE)
            break;
    }
    taskEXIT_CRITICAL();
    if (offset == CAN_PORT_TX_SLOTS)
        return 0;
    if (HAL_CAN_GetTxMailboxesFreeLevel(port->handle) == 0u)
    {
        ++port->diag.tx_hal_busy;
        return 0;
    }
    memset(&header, 0, sizeof(header));
    header.StdId = frame.std_id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = frame.dlc;
    header.TransmitGlobalTime = DISABLE;
    /* 关断检查和写邮箱连续执行，避免错误中断撤销后又装入旧帧。 */
    taskENTER_CRITICAL();
    if (port->discard_tx || (port->handle->Instance->ESR & CAN_ESR_BOFF))
    {
        taskEXIT_CRITICAL();
        return 0;
    }
    if (HAL_CAN_AddTxMessage(port->handle, &header, frame.data, &mailbox) != HAL_OK)
    {
        taskEXIT_CRITICAL();
        ++port->diag.tx_hal_busy;
        port->diag.last_hal_error = HAL_CAN_GetError(port->handle);
        return 0;
    }
    if (port->tx[index].sequence == frame.sequence)
        (void)xQueueReceive(port->tx[index].queue, &frame, 0u);
    port->tx_next_slot = (uint8_t)((index + 1u) % CAN_PORT_TX_SLOTS);
    ++port->diag.tx_sent;
    taskEXIT_CRITICAL();
    return 1;
}

/* ISR把FIFO取空；只发布标准数据帧，Device按自身频率读取。 */
static void CanPort_OnRxFifo0Pending(CanPort_t *port)
{
    while (HAL_CAN_GetRxFifoFillLevel(port->handle, CAN_RX_FIFO0))
    {
        CAN_RxHeaderTypeDef header;
        CanFrame_t frame;
        CanPortSlot_t *slot = 0;
        BaseType_t woken = pdFALSE;
        memset(&frame, 0, sizeof(frame));
        if (HAL_CAN_GetRxMessage(port->handle, CAN_RX_FIFO0, &header, frame.data) != HAL_OK)
        {
            port->diag.last_hal_error = HAL_CAN_GetError(port->handle);
            break;
        }
        ++port->diag.rx_isr_frames;
        if (header.IDE == CAN_ID_STD && header.RTR == CAN_RTR_DATA && header.StdId <= 0x7FFu &&
            header.DLC <= 8u)
        {
            slot = CanPort_FindRx(port, (uint16_t)header.StdId);
            if (!slot)
                ++port->diag.rx_slot_full;
        }
        if (!slot)
        {
            ++port->diag.rx_ignored;
            port->diag.last_ignored_frame = (header.StdId & 0x7FFu) | ((header.DLC & 0xFu) << 16) |
                                            (header.IDE ? 0x01000000u : 0u) | (header.RTR ? 0x02000000u : 0u);
            continue;
        }
        if (slot->sequence)
            ++port->diag.rx_overwrites;
        frame.bus = port->bus;
        frame.std_id = (uint16_t)header.StdId;
        frame.dlc = (uint8_t)header.DLC;
        frame.rx_timestamp_us = SystemTimebase_NowUs();
        frame.sequence = ++slot->sequence;
        xQueueOverwriteFromISR(slot->queue, &frame, &woken);
        ++port->diag.rx_route_hits;
        portYIELD_FROM_ISR(woken);
    }
}

/* bxCAN 自动重入，断线前的发送请求不跨故障保留。 */
static void CanPort_OnErrorFromISR(CanPort_t *port)
{
    uint32_t error;

    if ((port == 0) || (port->handle == 0))
    {
        return;
    }
    error = HAL_CAN_GetError(port->handle);
    (void)HAL_CAN_ResetError(port->handle); /* HAL 错误位累积，避免下次重复计数。 */
    if (port->handle->Instance->ESR & CAN_ESR_BOFF)
    {
        port->discard_tx = 1u;
        (void)HAL_CAN_AbortTxRequest(port->handle, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    }
    port->diag.hal_errors += 1u;
    port->diag.last_hal_error = error;
    if ((error & HAL_CAN_ERROR_RX_FOV0) != 0u)
    {
        port->diag.rx_fifo_overrun += 1u;
    }
    /* 错误也要唤醒 TX 任务：它可能在等 mailbox 空出来。 */
    CanPort_NotifyFromISR(port->tx_task);
}

/* ---- 公开总线接口、发送任务与HAL回调 ---- */

/* 把HAL句柄映射到两路私有公共端口。 */
static CanPort_t *Can_PortForHandle(const CAN_HandleTypeDef *hcan)
{
    if (hcan && hcan->Instance == CAN1)
        return &s_ports[CAN_BUS_1];
    if (hcan && hcan->Instance == CAN2)
        return &s_ports[CAN_BUS_2];
    return 0;
}
/* 启动两路CAN后，等待通知并发送最新命令。 */
void CanTx_Task(void *argument)
{
    TaskHandle_t task = xTaskGetCurrentTaskHandle();
    (void)argument;
    unsigned bus;
    for (bus = 0u; bus < CAN_BUS_COUNT; ++bus)
    {
        s_ports[bus].tx_task = task;
        (void)CanPort_Start(&s_ports[bus]);
    }
    for (;;)
    {
        for (bus = 0u; bus < CAN_BUS_COUNT; ++bus)
            while (CanPort_TrySendLatest(&s_ports[bus]))
            {
            }
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}
/* 复制调用方帧到公共发送队列。 */
int Can_SubmitTx(uint8_t bus, uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
    CanFrame_t frame;
    if (bus >= CAN_BUS_COUNT || !s_ports[bus].handle || !data || dlc > 8u || std_id > 0x7FFu)
        return 0;
    memset(&frame, 0, sizeof(frame));
    frame.bus = bus;
    frame.std_id = (uint16_t)std_id;
    frame.dlc = dlc;
    memcpy(frame.data, data, dlc);
    return CanPort_SubmitLatest(&s_ports[bus], &frame);
}
/* 调度器前初始化两路端口及静态队列，不创建任务或启动硬件。 */
int Can_Init(void)
{
    if (s_ports[CAN_BUS_1].handle || s_ports[CAN_BUS_2].handle)
        return 0;
    return CanPort_Init(&s_ports[CAN_BUS_1], &hcan1, CAN_BUS_1, 0u) &&
           CanPort_Init(&s_ports[CAN_BUS_2], &hcan2, CAN_BUS_2, 14u);
}

/* 不注册设备：由总线和ID取得最新原始副本。 */
int Can_ReadLatest(uint8_t bus, uint16_t std_id, CanFrame_t *out)
{
    if (bus >= CAN_BUS_COUNT)
        return 0;
    return CanPort_ReadLatest(&s_ports[bus], std_id, out);
}

/* 软件计数在临界区复制，ESR只读一次；诊断不改变控制器或队列。 */
void Can_GetBusDiag(uint8_t bus, CanBusDiag_t *out)
{
    const CanPort_t *port;
    uint32_t esr;
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (bus >= CAN_BUS_COUNT) return;
    port = &s_ports[bus];
    taskENTER_CRITICAL();
    out->rx_fifo_full = port->diag.rx_fifo_full;
    out->tx_submitted = port->diag.tx_submitted;
    out->tx_overwrites = port->diag.tx_overwrites;
    out->rx_slot_full = port->diag.rx_slot_full;
    out->rx_overwrites = port->diag.rx_overwrites;
    out->rx_frames = port->diag.rx_isr_frames;
    out->rx_route_hits = port->diag.rx_route_hits;
    out->rx_ignored = port->diag.rx_ignored;
    out->rx_fifo_overrun = port->diag.rx_fifo_overrun;
    out->hal_errors = port->diag.hal_errors;
    out->last_hal_error = port->diag.last_hal_error;
    out->start_failures = port->diag.start_failures;
    out->tx_sent = port->diag.tx_sent;
    out->tx_hal_busy = port->diag.tx_hal_busy;
    out->tx_slot_full = port->diag.tx_slot_full;
    out->last_ignored_frame = port->diag.last_ignored_frame;
    out->started = port->diag.started;
    taskEXIT_CRITICAL();
    out->stack_free_words_tx = port->tx_task ?
        (uint32_t)uxTaskGetStackHighWaterMark(port->tx_task) : 0u;
    if (!port->handle || !port->handle->Instance)
        return;
    esr = port->handle->Instance->ESR;
    out->tec = (uint8_t)((esr >> 16) & 0xFFu);
    out->rec = (uint8_t)((esr >> 24) & 0xFFu);
    out->lec = (uint8_t)((esr >> 4) & 0x07u);
    out->bus_off = (uint8_t)((esr & CAN_ESR_BOFF) != 0u);
    out->error_passive = (uint8_t)((esr & CAN_ESR_EPVF) != 0u);
    out->error_warning = (uint8_t)((esr & CAN_ESR_EWGF) != 0u);
}

/* ---- HAL 回调：同一个回调服务两路总线，按 Instance 分发 ---- */

/* HAL接收回调按端口分派原始帧存储。 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = Can_PortForHandle(hcan);

    if (port != 0)
    {
        CanPort_OnRxFifo0Pending(port);
    }
}

/* HAL回调记录对应FIFO满。 */
void HAL_CAN_RxFifo0FullCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = Can_PortForHandle(hcan);

    if (port != 0)
    {
        ++port->diag.rx_fifo_full;
    }
}

/* HAL邮箱0完成后通知发送任务。 */
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = Can_PortForHandle(hcan);

    if (port != 0)
    {
        CanPort_NotifyFromISR(port->tx_task);
    }
}

/* HAL邮箱1完成后通知发送任务。 */
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = Can_PortForHandle(hcan);

    if (port != 0)
    {
        CanPort_NotifyFromISR(port->tx_task);
    }
}

/* HAL邮箱2完成后通知发送任务。 */
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = Can_PortForHandle(hcan);

    if (port != 0)
    {
        CanPort_NotifyFromISR(port->tx_task);
    }
}

/* HAL错误回调只记录对应端口并通知发送任务。 */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = Can_PortForHandle(hcan);

    if (port != 0)
    {
        CanPort_OnErrorFromISR(port);
    }
}

