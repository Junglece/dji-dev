/* 本板UART逻辑端口、字节收发与诊断；不暴露HAL或DMA上下文。 */
#ifndef BOARD_UART_H
#define BOARD_UART_H
#include <stdint.h>

typedef enum
{
    BOARD_UART_1 = 0,
    BOARD_UART_3,
    BOARD_UART_6,
    BOARD_UART_COUNT
} BoardUartId_e;

typedef struct
{
    uint32_t hal_errors;      /* HAL 报告的 UART 错误次数 */
    uint32_t overrun_bytes;   /* DMA 绕圈超过消费者、已被覆盖的字节数 */
    uint32_t discarded_bytes; /* HAL 错误后按策略丢弃的未取字节数 */
    uint32_t start_failures;  /* 武装接收失败次数（失败即收不到数据，必须可见） */
} UartRxDiag_t;

/* 当前任务绑定唯一接收端口并首次武装DMA；其他任务重复绑定返回0。 */
int UartRx_Init(BoardUartId_e id);
/* 接收任务处理既有恢复；返回1时须丢弃协议残帧。 */
int UartRx_Recover(BoardUartId_e id);
/* 仅恢复待定期间使用短超时等待通知，正常无限等待。 */
int UartRx_RecoveryPending(BoardUartId_e id);
/* 复制新字节，lost报告DMA覆盖；未知端口返回0且lost=0。 */
uint32_t UartRx_Drain(BoardUartId_e id, uint8_t *dst, uint32_t capacity, uint32_t *lost);
/* 按需复制诊断；未绑定或未知端口返回零值。 */
void UartRx_GetDiagnostics(BoardUartId_e id, UartRxDiag_t *out);

/* 主机发送项上限；8项静态FIFO，只搬字节。 */
#define UART_TX_MAX_BYTES 128u
typedef struct
{
    uint32_t submitted, sent, dropped_full, dropped_oversize;
    uint32_t hal_errors, flush_timeouts, max_queued, task_stack_free_words;
} UartTxDiag_t;

/* 调度器前选择发送UART、创建FIFO与完成结果队列，不创建任务。 */
int UartTx_Init(BoardUartId_e id);
/* APP集中创建的唯一发送任务，参数未使用。 */
void UartTx_Task(void *argument);
/* 复制入队；wait_ms=0非阻塞，不表示已发上硬件。 */
int UartTx_Submit(const uint8_t *bytes, uint16_t length, uint32_t wait_ms);
/* 单一事务所有者等待自己的发送结果；超时/HAL错误返回0。 */
int UartTx_SubmitAndWait(const uint8_t *bytes, uint16_t length,
                         uint32_t submit_wait_ms, uint32_t timeout_ms);
/* 按需复制发送计数与栈余量。 */
void UartTx_GetDiagnostics(UartTxDiag_t *out);
/* USART6独立整帧DMA；一次只接纳一帧，不经过主机UART1发送FIFO。 */
#define UART_FRAME_TX_MAX_BYTES 128u
typedef enum
{
    UART_FRAME_TX_IDLE = 0,
    UART_FRAME_TX_BUSY,
    UART_FRAME_TX_COMPLETE,
    UART_FRAME_TX_ERROR
} UartFrameTxState_e;

/* 非阻塞复制并启动；0=未接纳。仅USART6可用，调用者负责发送频率。 */
int UartFrameTx_Submit(BoardUartId_e id, const uint8_t *bytes, uint16_t length);
/* COMPLETE只表示硬件发完，不代表对端收到；读取不清状态。 */
UartFrameTxState_e UartFrameTx_GetState(BoardUartId_e id);
#endif

