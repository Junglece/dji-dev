#ifndef APP_USER_SERVICE_CAN_SERVICE_H
#define APP_USER_SERVICE_CAN_SERVICE_H

#include <stdint.h>

/* P5.1 bring-up 专用帧。P9 冻结公共基线前必须删除或换成真实设备 Route。 */
#define CAN2_DIAG_REQUEST_ID  0x700u
#define CAN2_DIAG_RESPONSE_ID 0x701u

typedef struct
{
    uint32_t start_failures;
    uint32_t rx_isr_frames;
    uint32_t rx_route_hits;
    uint32_t rx_ignored;
    uint32_t rx_fifo_full;
    uint32_t rx_fifo_overrun;
    uint32_t parser_wakeups;
    uint32_t parsed_frames;
    uint32_t raw_overwrites;
    uint32_t tx_submitted;
    uint32_t tx_overwrites;
    uint32_t tx_sent;
    uint32_t tx_hal_busy;
    uint32_t hal_errors;
    uint32_t last_hal_error;
    uint32_t stack_free_words_parser;   /* 读取时才向 FreeRTOS 取，不是周期写入 */
    uint32_t stack_free_words_tx;
} CanServiceDiag_t;

/* 单路总线的只读诊断（P6a 台架入口用它看 CAN1；CAN2 的诊断沿用 CanServiceDiag_t，
 * 因为 0x40 状态快照已经按后者定型，不改既有线格式）。 */
typedef struct
{
    uint32_t rx_frames;        /* ISR 取走的帧数（含被丢弃的） */
    uint32_t rx_route_hits;    /* 命中 Route 表并写进槽的帧数 */
    uint32_t rx_ignored;       /* 没登记过的 ID，或 IDE/RTR/DLC 非法 */
    uint32_t rx_fifo_overrun;
    uint32_t hal_errors;
    uint32_t last_hal_error;
    uint32_t start_failures;
    uint32_t tx_sent;
    uint32_t tx_hal_busy;
    uint32_t last_ignored_frame;
    uint8_t  started;
    uint8_t  tec;              /* 发送错误计数：持续增长 = 总线上没有第二个节点在 ACK */
    uint8_t  rec;
    uint8_t  lec;
    uint8_t  bus_off;
    uint8_t  error_passive;
    uint8_t  error_warning;
} CanServiceBusDiag_t;

/* 在 MX_FREERTOS_Init() 的 USER CODE RTOS_THREADS 区调用一次。 */
int CanService_CreateTasks(void);

/* CAN1（台架）与 CAN2（诊断）各自的只读诊断。 */
void CanService_GetBusDiag(uint8_t bus, CanServiceBusDiag_t *out);

/* 往 CAN1 提交一帧（最新值语义，不排队）。**只有电机服务在台架脉冲窗口内调用**；
 * 它本身不做安全判断——"允不允许输出"的唯一裁决处是 SystemService_OutputAllowed()。 */
void CanService_SubmitCan1Frame(uint32_t std_id, const uint8_t *data, uint8_t dlc);

/* 主动叫醒 CAN TX 任务。台架命令窗口打开/关闭时必须调它：TX 任务在没有脉冲时睡在
 * portMAX_DELAY 上，不叫醒它，窗口内那一帧也不会发出去（P6a 第一版就踩了这个坑）。 */
void CanService_WakeTxTask(void);

/* 调试器/后续遥测只读快照；诊断没有控制权。 */
void CanService_GetDiagnostics(CanServiceDiag_t *out);

#endif /* APP_USER_SERVICE_CAN_SERVICE_H */
