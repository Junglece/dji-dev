#ifndef APP_USER_DEVICE_CAN_PORT_H
#define APP_USER_DEVICE_CAN_PORT_H

#include <stdbool.h>
#include <stdint.h>

#include "can.h"
#include "can_raw_slot.h"

#include "FreeRTOS.h"
#include "task.h"

/* 可实例化的 CAN 端口（bxCAN）：一个实例 = 一路总线（CAN1 / CAN2）。
 *
 * 为什么要这一层：原实现把 CAN2 写死在滤波器 bank、ISR 回调与 TX 槽里，想再加一路就得复制一遍。
 * 现在业务层只认"端口 + Route 表"：换总线只换实例，不动协议、不动任务。
 *
 * 滤波器策略（2026-09-24 决定）：**不做 ID 过滤**。总线上的设备是固定的，而"哪个 ID 进哪个槽"
 * 本来就由软件 Route 表决定；每加一个 ID 都要改滤波器会让扩展变麻烦，而且 CAN1/CAN2 的
 * 滤波器 bank 是共享资源，两路会互相牵制。
 *
 * 但有一个事实必须写清楚：**F4 的 bxCAN 没有"默认全收"**——一个可用滤波器都不装时，
 * 收到的帧会被**全部丢弃**（FIFO 永远空）。所以"不过滤"的正确实现是装**一个全通滤波器**
 * （掩码全 0），ID 判别交给 Route 表。CAN1 用 bank 0，CAN2 用 bank 14（双 CAN 的分界）。 */

typedef struct
{
    uint16_t      std_id;
    CanRawSlot_t *slot;
} CanPortRoute_t;

typedef struct
{
    uint32_t std_id;
    uint8_t  dlc;
    uint8_t  data[8];
} CanPortTxFrame_t;

typedef struct
{
    CanPortTxFrame_t  frame;
    volatile uint32_t submitted_sequence;   /* 0 = 这个槽还没被占用 */
    volatile uint32_t sent_sequence;
    volatile uint32_t pending;
} CanPortTxLatest_t;

/* 每总线固定发送槽数：**按 ID 隔离**，不同 ID 不再互相覆盖。
 * 为什么需要：0x200 台架命令帧与 0x132/0x133 回传帧必须能同时在飞；
 * 单一槽会让后提交的顶掉前一个（表现为"回传时断时续"或"台架命令丢帧"）。
 * 同 ID 更新覆盖自己；新 ID 用空槽；槽满拒绝并计 tx_slot_full。 */
#define CAN_PORT_TX_SLOTS 4u

/* 端口计数。ISR 与任务都会写，读的时候必须进临界区（见 CanPort_GetDiag）。 */
typedef struct
{
    uint32_t rx_isr_frames;     /* ISR 里从 FIFO 取走的帧数（含被丢弃的） */
    uint32_t rx_route_hits;     /* 命中 Route 表并写入槽的帧数 */
    uint32_t rx_ignored;        /* 没有 Route 命中，或 IDE/RTR/DLC 非法 */
    uint32_t rx_fifo_full;
    uint32_t rx_fifo_overrun;
    uint32_t tx_submitted;
    uint32_t tx_overwrites;     /* 上一帧还没发出去就被新值覆盖的次数 */
    uint32_t tx_slot_full;      /* 不同 ID 超过固定槽数，新 ID 被拒绝的次数 */
    uint32_t tx_sent;
    uint32_t tx_hal_busy;
    uint32_t hal_errors;
    uint32_t last_hal_error;
    uint32_t start_failures;
    uint32_t last_ignored_frame;  /* StdId(bit0..10) | DLC(bit16..19) | IDE(bit24) | RTR(bit25) */
    uint8_t  started;
} CanPortDiag_t;

typedef struct
{
    CAN_HandleTypeDef     *handle;      /* &hcan1 / &hcan2（CubeMX 生成） */
    uint8_t                bus;         /* 1 / 2，写进 Raw Slot 便于区分来源 */
    uint32_t               filter_bank; /* 本端口使用的滤波器起始 bank */
    const CanPortRoute_t  *routes;
    uint32_t               route_count;
    CanPortTxLatest_t      tx_slots[CAN_PORT_TX_SLOTS];
    uint32_t               tx_cursor;   /* 扫槽游标：让每个待发 ID 都轮得到，不是总发第一个 */
    volatile CanPortDiag_t diag;
    TaskHandle_t           parser_task; /* 收到有效帧后通知它 */
    TaskHandle_t           tx_task;     /* 有帧可发 / 发送完成后通知它 */
} CanPort_t;

/* 装全通滤波器 + 启动 + 打开通知。返回 1 成功；失败时 diag.start_failures 与 last_hal_error 有值。 */
int CanPort_Start(CanPort_t *port);

/* Route 表查找（ISR 里调用，必须快：目前是线性表，条目数是个位数）。 */
CanRawSlot_t *CanPort_FindRoute(CanPort_t *port, uint16_t std_id);

/* 提交"最新值"发送（不排队、不补发）：同一 ID 的旧值会被新值覆盖，不同 ID 各占一槽。 */
void CanPort_SubmitLatest(CanPort_t *port, const CanPortTxFrame_t *frame);

/* 尝试把最新值发出去。返回 1 = 发了一帧，0 = 没有待发或硬件忙。 */
int CanPort_TrySendLatest(CanPort_t *port);

/* 由 HAL 的 RX FIFO0 挂起回调调用：把 FIFO 里的帧全部取走并按 Route 表分发。 */
void CanPort_OnRxFifo0Pending(CanPort_t *port);

void CanPort_OnFifoFullFromISR(CanPort_t *port);
void CanPort_OnTxCompleteFromISR(CanPort_t *port);
void CanPort_OnErrorFromISR(CanPort_t *port);

/* 线程安全地把计数拷出来。 */
void CanPort_GetDiag(const CanPort_t *port, CanPortDiag_t *out);

/* 总线健康（直读 ESR）：TEC/REC 能区分"我们的发送没人应答"与"对端在说话但收不到"。
 * tec 持续增长基本就是"总线上没有第二个节点在 ACK"。 */
typedef struct
{
    uint8_t tec;
    uint8_t rec;
    uint8_t lec;        /* 最近一次错误码 */
    uint8_t bus_off;
    uint8_t error_passive;
    uint8_t error_warning;
} CanPortBusHealth_t;

void CanPort_GetBusHealth(const CanPort_t *port, CanPortBusHealth_t *out);

#endif /* APP_USER_DEVICE_CAN_PORT_H */
