#include "can_service.h"

#include <string.h>

#include "can.h"
#include "can_port.h"
#include "can_raw_slot.h"
#include "dji_motor_codec.h"
#include "esc_messages.h"
#include "esc_service.h"
#include "motor_service.h"
#include "system_service.h"
#include "timebase.h"

#include "FreeRTOS.h"
#include "task.h"

/* 一个解析任务 + 一个发送任务，服务两路端口；端口本身在 device/can/can_port.c。
 *
 * CAN2：本板 bring-up 诊断链 0x700 -> 0x701（P5.1 起就有，行为不许变）。
 * CAN1：P6a 台架上的 DJI M3508 反馈 0x201（**只读**；命令路径必须走台架租约，见 P6 交接文档 §3.4）。
 *
 * 滤波器：两路都装"全通"（掩码 0），ID 判别交给 Route 表——理由写在 can_port.h。 */

#define CAN_SERVICE_TASK_STACK_WORDS 512u
#define CAN_SERVICE_TASK_PRIORITY    (tskIDLE_PRIORITY + 4u)
#define CAN1_FILTER_BANK             0u    /* 双 CAN：bank 0-13 归 CAN1 */
#define CAN2_FILTER_BANK             14u   /* bank 14-27 归 CAN2 */

static CanRawSlot_t s_can2_diag_raw  = CAN_RAW_SLOT_INITIALIZER;
/* CAN1 上最多 8 个 DJI 电机的反馈（0x201..0x208）都要能收：台架第一轮实测发现
 * "总线在说话但一个 Route 都没命中"——只登记 ID 1 就永远看不到 ID 不为 1 的电调。
 * 每条 Route 一个最新值槽，解析任务逐个扫（8 条线性扫，代价可以忽略）。 */
#define CAN1_MOTOR_COUNT 8u
/* 8 路 PWM 电调的 CAN 命令帧：0x130（ch1..4）与 0x131（ch5..8）。 */
#define CAN1_ESC_ROUTE_COUNT 2u
#define CAN1_ROUTE_COUNT (CAN1_MOTOR_COUNT + CAN1_ESC_ROUTE_COUNT)

static CanRawSlot_t s_can1_motor_raw[CAN1_MOTOR_COUNT];   /* 静态零初始化 = 未发布 */
static CanRawSlot_t s_can1_esc_raw[CAN1_ESC_ROUTE_COUNT];
static CanPortRoute_t s_can1_routes[CAN1_ROUTE_COUNT];    /* 运行期在 CanService_InitPorts 里填 */

static const CanPortRoute_t s_can2_routes[] =
{
    { CAN2_DIAG_REQUEST_ID, &s_can2_diag_raw }
};

static CanPort_t s_can1_port;
static CanPort_t s_can2_port;

static StaticTask_t s_parser_tcb;
static StackType_t  s_parser_stack[CAN_SERVICE_TASK_STACK_WORDS];
static TaskHandle_t s_parser_task;

static StaticTask_t s_tx_tcb;
static StackType_t  s_tx_stack[CAN_SERVICE_TASK_STACK_WORDS];
static TaskHandle_t s_tx_task;

/* 解析侧计数（端口计数在各自的 CanPortDiag_t 里）。 */
static volatile CanServiceDiag_t s_diag;

static void CanService_InitPorts(void)
{
    uint32_t i;

    (void)memset(&s_can1_port, 0, sizeof(s_can1_port));
    s_can1_port.handle      = &hcan1;
    s_can1_port.bus         = 1u;
    s_can1_port.filter_bank = CAN1_FILTER_BANK;
    for (i = 0u; i < CAN1_MOTOR_COUNT; ++i)
    {
        s_can1_routes[i].std_id = (uint16_t)(DJI_MOTOR_FEEDBACK_ID_BASE + 1u + i);
        s_can1_routes[i].slot   = &s_can1_motor_raw[i];
    }
    /* 电调命令帧接在电机反馈之后：0x130/0x131 -> EscService。 */
    s_can1_routes[CAN1_MOTOR_COUNT].std_id      = (uint16_t)PROTO_ESC_CMD_ID_LOW;
    s_can1_routes[CAN1_MOTOR_COUNT].slot        = &s_can1_esc_raw[0];
    s_can1_routes[CAN1_MOTOR_COUNT + 1u].std_id = (uint16_t)PROTO_ESC_CMD_ID_HIGH;
    s_can1_routes[CAN1_MOTOR_COUNT + 1u].slot   = &s_can1_esc_raw[1];

    s_can1_port.routes      = s_can1_routes;
    s_can1_port.route_count = CAN1_ROUTE_COUNT;

    (void)memset(&s_can2_port, 0, sizeof(s_can2_port));
    s_can2_port.handle      = &hcan2;
    s_can2_port.bus         = 2u;
    s_can2_port.filter_bank = CAN2_FILTER_BANK;
    s_can2_port.routes      = s_can2_routes;
    s_can2_port.route_count = (uint32_t)(sizeof(s_can2_routes) / sizeof(s_can2_routes[0]));
}

/* 同一个 HAL 回调服务两路总线，所以每次都要按 Instance 找到端口。 */
static CanPort_t *CanService_PortForHandle(const CAN_HandleTypeDef *hcan)
{
    if ((hcan != 0) && (hcan->Instance == CAN1))
    {
        return &s_can1_port;
    }
    if ((hcan != 0) && (hcan->Instance == CAN2))
    {
        return &s_can2_port;
    }
    return 0;
}

static void CanParserTask(void *argument)
{
    uint32_t last_sequence_can2 = 0u;
    uint32_t last_sequence_can1[CAN1_MOTOR_COUNT];
    uint32_t last_sequence_can1_esc[CAN1_ESC_ROUTE_COUNT];
    uint32_t motor_index;
    uint32_t esc_index;

    for (motor_index = 0u; motor_index < CAN1_MOTOR_COUNT; ++motor_index)
    {
        last_sequence_can1[motor_index] = 0u;
    }
    for (esc_index = 0u; esc_index < CAN1_ESC_ROUTE_COUNT; ++esc_index)
    {
        last_sequence_can1_esc[esc_index] = 0u;
    }

    (void)argument;
    s_parser_task = xTaskGetCurrentTaskHandle();
    s_can1_port.parser_task = s_parser_task;
    s_can2_port.parser_task = s_parser_task;

    /* 先起 CAN2（既有诊断链），再起 CAN1（台架）。任一失败只记计数，不影响另一个。 */
    (void)CanPort_Start(&s_can2_port);
    (void)CanPort_Start(&s_can1_port);

    for (;;)
    {
        CanRawFrame_t raw;

        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        s_diag.parser_wakeups += 1u;

        /* CAN2 诊断：0x700 -> 0x701 应答（保持 P5.1 的行为）。 */
        if (CanRawSlot_ReadChanged(&s_can2_diag_raw, &last_sequence_can2, &raw))
        {
            CanPortTxFrame_t response;

            (void)memset(&response, 0, sizeof(response));
            response.std_id = CAN2_DIAG_RESPONSE_ID;
            response.dlc    = 8u;
            (void)memcpy(response.data, raw.data, 4u);
            response.data[4] = (uint8_t)(raw.sequence & 0xFFu);
            response.data[5] = (uint8_t)((raw.sequence >> 8) & 0xFFu);
            response.data[6] = (uint8_t)((raw.sequence >> 16) & 0xFFu);
            response.data[7] = (uint8_t)((raw.sequence >> 24) & 0xFFu);
            s_diag.parsed_frames += 1u;
            s_diag.raw_overwrites = raw.overwritten;
            CanPort_SubmitLatest(&s_can2_port, &response);
        }

        /* CAN1 电调命令：0x130/0x131 -> EscService（8 路目标脉宽，钳位在里面做）。 */
        for (esc_index = 0u; esc_index < CAN1_ESC_ROUTE_COUNT; ++esc_index)
        {
            if (CanRawSlot_ReadChanged(&s_can1_esc_raw[esc_index],
                                       &last_sequence_can1_esc[esc_index], &raw))
            {
                EscService_OnCanFrame(&raw);
            }
        }

        /* CAN1 电机反馈：8 个 DJI ID 全扫，命中就解码（只读，不产生任何输出）。 */
        for (motor_index = 0u; motor_index < CAN1_MOTOR_COUNT; ++motor_index)
        {
            if (CanRawSlot_ReadChanged(&s_can1_motor_raw[motor_index],
                                       &last_sequence_can1[motor_index], &raw))
            {
                MotorService_OnCanFrame(&raw);
            }
        }
    }
}

static void CanTxTask(void *argument)
{
    (void)argument;
    s_tx_task = xTaskGetCurrentTaskHandle();
    s_can1_port.tx_task = s_tx_task;
    s_can2_port.tx_task = s_tx_task;

    for (;;)
    {
        /* CAN TX 只搬待发槽，不推进任何控制逻辑：控制步伐由 ControlTick 在 1 kHz
         * 上跑（app_tasks 组合）。这里没有待发帧就一直睡。 */
        while (CanPort_TrySendLatest(&s_can2_port) != 0)
        {
            /* 若提交期间又覆盖了新值，继续尝试最新一帧。 */
        }
        while (CanPort_TrySendLatest(&s_can1_port) != 0)
        {
        }

        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

void CanService_WakeTxTask(void)
{
    if (s_tx_task != 0)
    {
        xTaskNotifyGive(s_tx_task);
    }
}

void CanService_SubmitCan1Frame(uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
    CanPortTxFrame_t frame;

    if (data == 0)
    {
        return;
    }
    (void)memset(&frame, 0, sizeof(frame));
    frame.std_id = std_id;
    frame.dlc    = dlc;
    (void)memcpy(frame.data, data, sizeof(frame.data));
    CanPort_SubmitLatest(&s_can1_port, &frame);
}

int CanService_CreateTasks(void)
{
    uint32_t i;

    if ((s_parser_task != 0) || (s_tx_task != 0))
    {
        return 0;
    }

    CanService_InitPorts();
    CanRawSlot_Reset(&s_can2_diag_raw);
    for (i = 0u; i < CAN1_MOTOR_COUNT; ++i)
    {
        CanRawSlot_Reset(&s_can1_motor_raw[i]);
    }
    for (i = 0u; i < CAN1_ESC_ROUTE_COUNT; ++i)
    {
        CanRawSlot_Reset(&s_can1_esc_raw[i]);
    }
    MotorService_Init();
    (void)memset((void *)&s_diag, 0, sizeof(s_diag));

    s_tx_task = xTaskCreateStatic(CanTxTask,
                                  "CanTx",
                                  CAN_SERVICE_TASK_STACK_WORDS,
                                  0,
                                  CAN_SERVICE_TASK_PRIORITY,
                                  s_tx_stack,
                                  &s_tx_tcb);
    s_parser_task = xTaskCreateStatic(CanParserTask,
                                      "CanParse",
                                      CAN_SERVICE_TASK_STACK_WORDS,
                                      0,
                                      CAN_SERVICE_TASK_PRIORITY,
                                      s_parser_stack,
                                      &s_parser_tcb);
    return ((s_tx_task != 0) && (s_parser_task != 0)) ? 1 : 0;
}

void CanService_GetDiagnostics(CanServiceDiag_t *out)
{
    CanPortDiag_t port;

    if (out == 0)
    {
        return;
    }

    taskENTER_CRITICAL();
    (void)memcpy(out, (const void *)&s_diag, sizeof(*out));
    taskEXIT_CRITICAL();

    /* 0x40 状态快照里的 CAN 计数一直是 CAN2 的语义，继续报 CAN2。 */
    CanPort_GetDiag(&s_can2_port, &port);
    out->start_failures       = port.start_failures;
    out->rx_isr_frames        = port.rx_isr_frames;
    out->rx_route_hits        = port.rx_route_hits;
    out->rx_ignored           = port.rx_ignored;
    out->rx_fifo_full         = port.rx_fifo_full;
    out->rx_fifo_overrun      = port.rx_fifo_overrun;
    out->tx_submitted         = port.tx_submitted;
    out->tx_overwrites        = port.tx_overwrites;
    out->tx_sent              = port.tx_sent;
    out->tx_hal_busy          = port.tx_hal_busy;
    out->hal_errors           = port.hal_errors;
    out->last_hal_error       = port.last_hal_error;

    out->stack_free_words_parser = (s_parser_task != 0)
        ? (uint32_t)uxTaskGetStackHighWaterMark(s_parser_task) : 0u;
    out->stack_free_words_tx = (s_tx_task != 0)
        ? (uint32_t)uxTaskGetStackHighWaterMark(s_tx_task) : 0u;
}

void CanService_GetBusDiag(uint8_t bus, CanServiceBusDiag_t *out)
{
    CanPortDiag_t        port;
    CanPortBusHealth_t   health;
    CanPort_t           *source;

    if (out == 0)
    {
        return;
    }
    source = (bus == 1u) ? &s_can1_port : &s_can2_port;
    CanPort_GetDiag(source, &port);
    (void)memset(&health, 0, sizeof(health));
    CanPort_GetBusHealth(source, &health);

    out->rx_frames       = port.rx_isr_frames;
    out->rx_route_hits   = port.rx_route_hits;
    out->rx_ignored      = port.rx_ignored;
    out->rx_fifo_overrun = port.rx_fifo_overrun;
    out->hal_errors      = port.hal_errors;
    out->last_hal_error  = port.last_hal_error;
    out->start_failures  = port.start_failures;
    out->tx_sent         = port.tx_sent;
    out->tx_hal_busy     = port.tx_hal_busy;
    out->last_ignored_frame = port.last_ignored_frame;
    out->started         = port.started;
    out->tec             = health.tec;
    out->rec             = health.rec;
    out->lec             = health.lec;
    out->bus_off         = health.bus_off;
    out->error_passive   = health.error_passive;
    out->error_warning   = health.error_warning;
}

/* ---- HAL 回调：同一个回调服务两路总线，按 Instance 分发 ---- */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = CanService_PortForHandle(hcan);

    if (port != 0)
    {
        CanPort_OnRxFifo0Pending(port);
    }
}

void HAL_CAN_RxFifo0FullCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = CanService_PortForHandle(hcan);

    if (port != 0)
    {
        CanPort_OnFifoFullFromISR(port);
    }
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = CanService_PortForHandle(hcan);

    if (port != 0)
    {
        CanPort_OnTxCompleteFromISR(port);
    }
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = CanService_PortForHandle(hcan);

    if (port != 0)
    {
        CanPort_OnTxCompleteFromISR(port);
    }
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = CanService_PortForHandle(hcan);

    if (port != 0)
    {
        CanPort_OnTxCompleteFromISR(port);
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    CanPort_t *port = CanService_PortForHandle(hcan);

    if (port != 0)
    {
        CanPort_OnErrorFromISR(port);
    }
}
