/* 主机接收任务、帧解析和链路诊断。 */
#ifndef HOST_LINK_H
#define HOST_LINK_H

#include <stdint.h>

/* 主机链路所有者：UART接收通知→取字节→解析帧→同步调用host_requests。
 * host_tx负责编码，board_uart负责硬件发送。遥测由host_debug组织，本模块不包含设备逻辑。 */

typedef struct
{
    uint32_t rx_bytes;          /* 已从端口取走的字节数 */
    uint32_t rx_lost_bytes;     /* 未能取走的字节数（被覆盖 + 错误后丢弃） */
    uint32_t rx_hal_errors;     /* USART1 HAL 错误次数 */
    uint32_t rx_start_failures; /* 武装接收失败次数 */
    uint32_t frames_ok;         /* 通过 CRC 的完整请求帧数 */
    uint32_t crc_errors;        /* CRC 校验失败的帧数 */
    uint32_t length_errors;     /* 头部声明长度非法的帧数 */
    uint32_t frame_timeouts;    /* 残帧超时被丢弃的次数 */
    uint32_t unknown_msg_id;    /* 未知消息号的请求数 */
    uint32_t err_state;         /* 当前状态不接受的请求数（OTA 消息落到 APP） */
    uint32_t rx_responses;      /* 收到的响应帧数；设备不主动发请求，正常恒为 0 */
    uint32_t tx_submitted;      /* 主机UART已入队帧数，含应答与遥测 */
    uint32_t tx_sent;           /* 主机UART已发送帧数，含应答与遥测 */
    uint32_t tx_dropped;        /* 队满/超长/编码拒绝次数，含应答与遥测 */
    uint32_t task_stack_free_words;     /* 接收任务栈水位，读取时才取 */
    uint32_t tx_task_stack_free_words;  /* 发送任务栈水位（转发发送服务的实测值） */
} HostLinkDiag_t;

/* APP集中创建的接收/解析任务，argument指向APP静态保存的const BoardUartId_e逻辑编号。 */
void HostLink_RxTask(void *argument);

/* 查询时组合链路/UART诊断；栈水位为当前调用任务，状态请求由Host RX调用。 */
void HostLink_GetDiagnostics(HostLinkDiag_t *out);

#endif /* HOST_LINK_H */
