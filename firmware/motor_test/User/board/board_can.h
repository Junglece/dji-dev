/* 本板两路CAN的原始帧存储、唯一发送任务与只读诊断；公开接口不泄露HAL。 */
#ifndef BOARD_CAN_H
#define BOARD_CAN_H

#include <stdint.h>

/* Zero-based software port indices for physical CAN1 and CAN2. */
enum { CAN_BUS_1, CAN_BUS_2, CAN_BUS_COUNT };

/* 标准数据帧的完整副本；sequence由本总线同ID每次接收递增。 */
typedef struct
{
    uint32_t rx_timestamp_us;
    uint32_t sequence;
    uint16_t std_id;
    uint8_t bus, dlc;
    uint8_t data[8];
} CanFrame_t;

/* 单路诊断；0x40仍按CAN2编码，线格式不变。 */
typedef struct
{
    uint32_t rx_frames;     /* ISR 取走的帧数（含被丢弃的） */
    uint32_t rx_route_hits; /* 接收并存入最新帧队列 */
    uint32_t rx_ignored;    /* RX容量耗尽或帧类型/DLC非法 */
    uint32_t rx_fifo_overrun;
    uint32_t rx_fifo_full;
    uint32_t rx_slot_full;  /* 无可用接收槽时丢弃的新 ID 帧数 */
    uint32_t rx_overwrites; /* 已有ID被新帧替换 */
    uint32_t hal_errors;
    uint32_t last_hal_error;
    uint32_t start_failures;
    uint32_t tx_submitted;
    uint32_t tx_overwrites;
    uint32_t tx_sent;
    uint32_t tx_hal_busy;
    uint32_t tx_slot_full;
    uint32_t last_ignored_frame;
    uint32_t stack_free_words_tx; /* 共享发送任务栈水位，查询时读取。 */
    uint8_t started;
    uint8_t tec; /* 发送错误计数：持续增长 = 总线上没有第二个节点在 ACK */
    uint8_t rec;
    uint8_t lec;
    uint8_t bus_off;
    uint8_t error_passive;
    uint8_t error_warning;
} CanBusDiag_t;

/* 调度器前初始化两路端口及队列，不创建任务。 */
int Can_Init(void);
/* APP集中创建的唯一发送任务；参数未使用，入口启动两路CAN。 */
void CanTx_Task(void *argument);

/* 任务按总线+标准ID读取最新原始帧副本，Peek不取走；未知ID不改out。 */
int Can_ReadLatest(uint8_t bus, uint16_t std_id, CanFrame_t *out);


/* 按总线读取端口诊断。 */
void Can_GetBusDiag(uint8_t bus, CanBusDiag_t *out);

/* 任务提交完整标准帧到对应ID的长度1队列；成功不代表已上总线。 */
int Can_SubmitTx(uint8_t bus, uint32_t std_id, const uint8_t *data, uint8_t dlc);

#endif /* BOARD_CAN_H */

