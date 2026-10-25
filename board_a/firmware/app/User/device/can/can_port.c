#include "can_port.h"

#include <string.h>

#include "timebase.h"

static void CanPort_NotifyFromISR(TaskHandle_t task)
{
    BaseType_t woken = pdFALSE;

    if (task != 0)
    {
        (void)vTaskNotifyGiveFromISR(task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

int CanPort_Start(CanPort_t *port)
{
    CAN_FilterTypeDef filter;
    uint32_t          it;

    if ((port == 0) || (port->handle == 0))
    {
        return 0;
    }

    /* 全通滤波器：掩码全 0 = 任何 ID 都收。理由见头文件——"不装滤波器"在 F4 上等于"全丢"。 */
    (void)memset(&filter, 0, sizeof(filter));
    filter.FilterBank           = port->filter_bank;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = 0u;
    filter.FilterIdLow          = 0u;
    filter.FilterMaskIdHigh     = 0u;
    filter.FilterMaskIdLow      = 0u;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation     = ENABLE;
    /* 分界固定 14：CAN1 用 bank 0..13、CAN2 用 14..27（28 个 bank 对半分）。
     * 不能用本端口的起始 bank 当分界——CAN1 传 0 会把 CAN2 的分界写成 0，两路抢 bank。 */
    filter.SlaveStartFilterBank = 14u;

    it = CAN_IT_RX_FIFO0_MSG_PENDING |
         CAN_IT_RX_FIFO0_FULL |
         CAN_IT_RX_FIFO0_OVERRUN |
         CAN_IT_TX_MAILBOX_EMPTY |
         CAN_IT_ERROR_WARNING |
         CAN_IT_ERROR_PASSIVE |
         CAN_IT_BUSOFF |
         CAN_IT_LAST_ERROR_CODE |
         CAN_IT_ERROR;

    if ((HAL_CAN_ConfigFilter(port->handle, &filter) != HAL_OK) ||
        (HAL_CAN_Start(port->handle) != HAL_OK) ||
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

CanRawSlot_t *CanPort_FindRoute(CanPort_t *port, uint16_t std_id)
{
    uint32_t index;

    for (index = 0u; index < port->route_count; ++index)
    {
        if (port->routes[index].std_id == std_id)
        {
            return port->routes[index].slot;
        }
    }
    return 0;
}

void CanPort_SubmitLatest(CanPort_t *port, const CanPortTxFrame_t *frame)
{
    CanPortTxLatest_t *slot = 0;
    uint32_t           index;
    uint32_t           previous_pending;

    if ((port == 0) || (frame == 0))
    {
        return;
    }

    taskENTER_CRITICAL();

    /* 1) 同 ID 优先：覆盖自己那一槽，不动别的 ID。 */
    for (index = 0u; index < CAN_PORT_TX_SLOTS; ++index)
    {
        if ((port->tx_slots[index].submitted_sequence != 0u) &&
            (port->tx_slots[index].frame.std_id == frame->std_id))
        {
            slot = &port->tx_slots[index];
            break;
        }
    }
    /* 2) 新 ID：占一个还没用过的空槽。 */
    if (slot == 0)
    {
        for (index = 0u; index < CAN_PORT_TX_SLOTS; ++index)
        {
            if (port->tx_slots[index].submitted_sequence == 0u)
            {
                slot = &port->tx_slots[index];
                break;
            }
        }
    }
    /* 3) 槽满：拒绝新 ID（提交返回语义仍是 void，由计数暴露），不覆盖别人的帧。 */
    if (slot == 0)
    {
        port->diag.tx_slot_full += 1u;
        taskEXIT_CRITICAL();
        return;
    }

    previous_pending = slot->pending;
    (void)memcpy(&slot->frame, frame, sizeof(*frame));
    slot->submitted_sequence += 1u;
    slot->pending = 1u;
    port->diag.tx_submitted += 1u;
    if (previous_pending != 0u)
    {
        port->diag.tx_overwrites += 1u;
    }
    taskEXIT_CRITICAL();

    if (port->tx_task != 0)
    {
        xTaskNotifyGive(port->tx_task);
    }
}

int CanPort_TrySendLatest(CanPort_t *port)
{
    CAN_TxHeaderTypeDef header;
    CanPortTxFrame_t    frame;
    CanPortTxLatest_t  *slot;
    uint32_t            mailbox;
    uint32_t            sequence;
    uint32_t            index;
    uint32_t            slot_index = CAN_PORT_TX_SLOTS;
    HAL_StatusTypeDef   status;

    if ((port == 0) || (port->handle == 0))
    {
        return 0;
    }

    /* 扫槽从上次位置往后走（轮转），避免一直只发第一个有待发帧的 ID。 */
    taskENTER_CRITICAL();
    for (index = 0u; index < CAN_PORT_TX_SLOTS; ++index)
    {
        uint32_t candidate = (port->tx_cursor + index) % CAN_PORT_TX_SLOTS;

        if (port->tx_slots[candidate].pending != 0u)
        {
            slot_index = candidate;
            break;
        }
    }
    if (slot_index == CAN_PORT_TX_SLOTS)
    {
        taskEXIT_CRITICAL();
        return 0;
    }
    slot     = &port->tx_slots[slot_index];
    (void)memcpy(&frame, &slot->frame, sizeof(frame));
    sequence = slot->submitted_sequence;
    port->tx_cursor = (slot_index + 1u) % CAN_PORT_TX_SLOTS;
    taskEXIT_CRITICAL();

    if (HAL_CAN_GetTxMailboxesFreeLevel(port->handle) == 0u)
    {
        port->diag.tx_hal_busy += 1u;
        return 0;
    }

    (void)memset(&header, 0, sizeof(header));
    header.StdId              = frame.std_id;
    header.IDE                = CAN_ID_STD;
    header.RTR                = CAN_RTR_DATA;
    header.DLC                = frame.dlc;
    header.TransmitGlobalTime = DISABLE;
    status = HAL_CAN_AddTxMessage(port->handle, &header, frame.data, &mailbox);
    if (status != HAL_OK)
    {
        port->diag.tx_hal_busy += 1u;
        port->diag.last_hal_error = HAL_CAN_GetError(port->handle);
        return 0;
    }

    /* 只有"提交的还是我发出去的那一版"才清 pending：期间又有新值进来就留着，
     * 由下一次 TrySend 发最新版。 */
    taskENTER_CRITICAL();
    if (slot->submitted_sequence == sequence)
    {
        slot->pending       = 0u;
        slot->sent_sequence = sequence;
    }
    port->diag.tx_sent += 1u;
    taskEXIT_CRITICAL();
    return 1;
}

void CanPort_OnRxFifo0Pending(CanPort_t *port)
{
    uint32_t accepted = 0u;

    if ((port == 0) || (port->handle == 0))
    {
        return;
    }

    /* 一次取空：用 while + fill level，避免"ISR 还没退又进来"丢帧（FIFO 深度只有 3）。 */
    while (HAL_CAN_GetRxFifoFillLevel(port->handle, CAN_RX_FIFO0) != 0u)
    {
        CAN_RxHeaderTypeDef header;
        uint8_t             data[8];

        if (HAL_CAN_GetRxMessage(port->handle, CAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            port->diag.last_hal_error = HAL_CAN_GetError(port->handle);
            break;
        }
        port->diag.rx_isr_frames += 1u;
        if ((header.IDE == CAN_ID_STD) && (header.RTR == CAN_RTR_DATA) && (header.DLC <= 8u))
        {
            CanRawSlot_t *slot = CanPort_FindRoute(port, (uint16_t)header.StdId);

            if (slot != 0)
            {
                CanRawSlot_WriteFromISR(slot,
                                        port->bus,
                                        (uint16_t)header.StdId,
                                        (uint8_t)header.DLC,
                                        data,
                                        Timebase_NowUs());
                port->diag.rx_route_hits += 1u;
                accepted += 1u;
            }
            else
            {
                /* 没登记过的 ID：只计数，并把帧头打包记下来——"总线在说话但 Route 不命中"
                 * 时，这一项是唯一能告诉你对方到底用什么 ID 的证据。 */
                port->diag.rx_ignored += 1u;
                port->diag.last_ignored_frame =
                    ((uint32_t)header.StdId & 0x7FFu) |
                    (((uint32_t)header.DLC & 0xFu) << 16) |
                    ((header.IDE != 0u) ? 0x01000000u : 0u) |
                    ((header.RTR != 0u) ? 0x02000000u : 0u);
            }
        }
        else
        {
            port->diag.rx_ignored += 1u;
            port->diag.last_ignored_frame =
                ((uint32_t)header.StdId & 0x7FFu) |
                (((uint32_t)header.DLC & 0xFu) << 16) |
                ((header.IDE != 0u) ? 0x01000000u : 0u) |
                ((header.RTR != 0u) ? 0x02000000u : 0u);
        }
    }

    if (accepted != 0u)
    {
        CanPort_NotifyFromISR(port->parser_task);
    }
}

void CanPort_OnFifoFullFromISR(CanPort_t *port)
{
    if (port != 0)
    {
        port->diag.rx_fifo_full += 1u;
    }
}

void CanPort_OnTxCompleteFromISR(CanPort_t *port)
{
    if (port != 0)
    {
        CanPort_NotifyFromISR(port->tx_task);
    }
}

void CanPort_OnErrorFromISR(CanPort_t *port)
{
    uint32_t error;

    if ((port == 0) || (port->handle == 0))
    {
        return;
    }
    error = HAL_CAN_GetError(port->handle);
    port->diag.hal_errors += 1u;
    port->diag.last_hal_error = error;
    if ((error & HAL_CAN_ERROR_RX_FOV0) != 0u)
    {
        port->diag.rx_fifo_overrun += 1u;
    }
    /* 错误也要唤醒 TX 任务：它可能在等 mailbox 空出来。 */
    CanPort_NotifyFromISR(port->tx_task);
}

void CanPort_GetBusHealth(const CanPort_t *port, CanPortBusHealth_t *out)
{
    uint32_t esr;

    if ((port == 0) || (out == 0) || (port->handle == 0) || (port->handle->Instance == 0))
    {
        return;
    }
    esr = port->handle->Instance->ESR;
    out->tec           = (uint8_t)((esr >> 16) & 0xFFu);
    out->rec           = (uint8_t)((esr >> 24) & 0xFFu);
    out->lec           = (uint8_t)((esr >> 4) & 0x07u);
    out->bus_off       = (uint8_t)((esr & CAN_ESR_BOFF) != 0u);
    out->error_passive = (uint8_t)((esr & CAN_ESR_EPVF) != 0u);
    out->error_warning = (uint8_t)((esr & CAN_ESR_EWGF) != 0u);
}

void CanPort_GetDiag(const CanPort_t *port, CanPortDiag_t *out)
{
    if ((port == 0) || (out == 0))
    {
        return;
    }
    taskENTER_CRITICAL();
    (void)memcpy(out, (const void *)&port->diag, sizeof(*out));
    taskEXIT_CRITICAL();
}
