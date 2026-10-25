#ifndef APP_USER_SERVICE_HOST_LINK_H
#define APP_USER_SERVICE_HOST_LINK_H

#include <stdint.h>

/* 上位机链路（UART7，921600 8N1；2026-09-25 由 115200 提速，帧格式/CRC/会话语义都没变。
 * A 板 USART1(PB6/PB7) 是 DBUS 口）：帧解析、命令分发与链路计数。
 *
 * 三维分工（P5.2a 起）：
 *   uart_rx_port     循环 DMA + IDLE 收字节，中断只记进度并通知（ADR-006）
 *   host_link        本模块：接收任务里取字节、解析帧、分发命令，不直接碰外设
 *   uart_tx_service  唯一发送所有者，事务响应走有界队列（ADR-007 语义 4）
 *
 * 为什么不再由 SystemService 每 10ms 轮询（P5.2a 之前）：见 uart_rx_port.h。
 *
 * 当前实现 PING（协议能力协商）与 ENTER_UPGRADE（请求进入升级）。
 * 设备身份不进协议：不实现 QUERY_INFO，也不需要上位机核对板卡（ADR-015）。
 * 调参/状态/遥测（号段 0x40..0x7F）在 P5.2b 接入，此处不写占位实现。
 */

typedef struct
{
    uint32_t rx_bytes;          /* 已从端口取走的字节数 */
    uint32_t rx_lost_bytes;     /* 未能取走的字节数（被覆盖 + 错误后丢弃） */
    uint32_t rx_hal_errors;     /* UART7 HAL 错误次数 */
    uint32_t rx_start_failures; /* 武装接收失败次数 */
    uint32_t frames_ok;         /* 通过 CRC 的完整请求帧数 */
    uint32_t crc_errors;        /* CRC 校验失败的帧数 */
    uint32_t length_errors;     /* 头部声明长度非法的帧数 */
    uint32_t frame_timeouts;    /* 残帧超时被丢弃的次数 */
    uint32_t unknown_msg_id;    /* 未知消息号的请求数 */
    uint32_t err_state;         /* 当前状态不接受的请求数（OTA 消息落到 APP） */
    uint32_t rx_responses;      /* 收到的响应帧数；设备不主动发请求，正常恒为 0 */
    uint32_t tx_submitted;      /* 已入队的响应数 */
    uint32_t tx_sent;           /* 已发出的响应数 */
    uint32_t tx_dropped;        /* 被丢弃的响应数（队列满或超长） */
    uint32_t task_stack_free_words;     /* 接收任务栈水位，读取时才取 */
    uint32_t tx_task_stack_free_words;  /* 发送任务栈水位（转发发送服务的实测值） */
} HostLinkDiag_t;

/* 创建 UART 接收任务并启动 UART 发送服务。
 * 在 MX_FREERTOS_Init() 的 USER CODE RTOS_THREADS 区调用一次；
 * 接收由任务自己武装，MX_UART7_Init() 必须已经执行。 */
int HostLink_CreateTasks(void);

/* 调试器与后续遥测只读快照；诊断没有控制权（ADR-012）。任务上下文调用。 */
void HostLink_GetDiagnostics(HostLinkDiag_t *out);

#endif /* APP_USER_SERVICE_HOST_LINK_H */
