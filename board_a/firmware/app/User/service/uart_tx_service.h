#ifndef APP_USER_SERVICE_UART_TX_SERVICE_H
#define APP_USER_SERVICE_UART_TX_SERVICE_H

#include <stdint.h>

/* UART7 发送服务（A 板主机链路）：全工程唯一的串口发送所有者（ADR-007 语义 4）。
 *
 * 事务响应"每次都必须处理"，所以用有界队列，而不是最新值槽（CAN 周期数据才用
 * 最新值语义）。队列满时丢弃并计数，由主机重发覆盖——协议本身就是帧级可重试的，
 * 不在这里等一个可能永远不来的空闲时刻。
 *
 * 队满时提交方最多等 PROTO_PARAM_UART_TX_SUBMIT_WAIT_MS（默认 10ms，是主机可改的 RAM
 * 参数）再丢弃：唯一的提交方是 UART 接收任务，它停下就会让循环 DMA 覆盖还没取走的
 * 字节，所以等待时间必须小于接收端口的余量——512B @115200 约 44ms，@921600 只剩约
 * 5.6ms，**默认 10ms 在 921600 下已经不满足这条不变式**（单帧请求/响应流量下余量够，
 * 连续多帧才有风险；上板实测后再决定改等待时间还是加大缓冲）。等待超过余量就不再等，
 * 宁可计数丢弃，
 * 由主机重发覆盖。发送任务绝不在持有接收路径的状态时等待。
 *
 * 队列项长度固定为 UART_TX_SERVICE_MAX_FRAME_BYTES，超长帧直接拒绝并计数，
 * 而不是为 1KB 上限预留整条队列（APP 侧当前最长响应是 PING 能力的 22B）。
 */

#define UART_TX_SERVICE_MAX_FRAME_BYTES 128u

typedef struct
{
    uint32_t submitted;        /* 成功入队次数 */
    uint32_t sent;             /* HAL 发送成功次数 */
    uint32_t dropped_full;     /* 队列满丢弃次数 */
    uint32_t dropped_oversize; /* 帧长超过队列项上限，未入队 */
    uint32_t hal_errors;       /* HAL_UART_Transmit 返回非 OK */
    uint32_t flush_timeouts;   /* 等待"已发完"超时次数 */
    uint32_t max_queued;       /* 历史最大队列深度，用于校核队列深度选型 */
    uint32_t task_stack_free_words;  /* 发送任务栈水位，读取时才取 */
} UartTxServiceDiag_t;

/* 在 MX_FREERTOS_Init() 的 USER CODE RTOS_THREADS 区调用一次（经 HostLink_CreateTasks）。 */
int UartTxService_CreateTask(void);

/* 提交一帧响应；成功返回 1，被拒绝（队列满或超长）返回 0 并计数。
 * 入队后立即返回，不等待真正发出。 */
int UartTxService_SubmitTransaction(uint8_t msg_id, uint8_t status, uint16_t seq,
                                    uint32_t op_id, uint32_t value,
                                    const uint8_t *payload, uint16_t length);

/* 提交并等到该帧真正发完（HAL_UART_Transmit 结束时会等 TC）。
 * 只给"发完才能复位"的响应使用：当前是 ENTER_UPGRADE。
 * timeout_ms 内没等到返回 0 并计数——调用方仍应按自己的语义继续（升级应答丢失，
 * 主机重试；不复位会让主机一直等）。 */
int UartTxService_SubmitAndFlush(uint8_t msg_id, uint8_t status, uint16_t seq,
                                 uint32_t op_id, uint32_t value,
                                 const uint8_t *payload, uint16_t length,
                                 uint32_t timeout_ms);

/* 调试器与后续遥测只读快照；诊断没有控制权（ADR-012）。 */
void UartTxService_GetDiagnostics(UartTxServiceDiag_t *out);

#endif /* APP_USER_SERVICE_UART_TX_SERVICE_H */
