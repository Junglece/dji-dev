#ifndef APP_USER_SERVICE_UART_RX_PORT_H
#define APP_USER_SERVICE_UART_RX_PORT_H

#include <stdint.h>

/* UART7 接收端口（A 板：J42 USER串口，PE7=RX/PE8=TX）：循环 DMA + IDLE，中断只记进度并通知任务（ADR-006）。
 *
 * 为什么换掉字节中断 + 10ms 轮询（P5.2a 之前）：
 *   P1 版每字节一次中断，而取字节放在 SystemService 的 10ms 轮询里、每轮只处理
 *   一帧。115200 下线路约 720 帧/s（921600 下约 5760 帧/s），256B 环形缓冲几十毫秒就被写穿，溢出既没有
 *   计数也没有背压——表现为"发得快就不应答"。
 *   现在换成循环 DMA：中断只更新写入偏移并通知，取字节由数据到达驱动的接收任务
 *   完成，一直取到没有新字节才睡。
 *
 * 所有者：
 *   外设与 DMA 只由 UartRxPort_Init() 武装；HAL 的 UART 回调只在本模块实现；
 *   字节只由 UART 接收任务经 UartRxPort_Drain() 取走（单一消费者）。
 *   本模块不解释字节含义，帧解析在 host_link。
 *
 * HAL 行为依据（本工程 Drivers 里的实现，不是推测）：
 *   循环 DMA 下 IDLE / 半传输 / 全传输都只回调、不结束接收；
 *   IDLE 回调的 Size 是"本圈已写入的偏移"。任何 UART 错误在 DMA 接收下都被 HAL
 *   当作阻塞错误：结束本次接收并中止 DMA，所以必须在错误回调里立即重新武装。
 */

void UartRxPort_Init(void);   /* 以当前任务为通知目标并武装接收；须在 MX_USART1_UART_Init （MX_UART7_Init）之后 */

/* 取走自上次调用以来 DMA 已写入的新字节。
 *   dst      ：目标缓冲
 *   capacity ：本次最多写入的字节数，多出的留到下一次
 *   lost     ：非 0 表示期间有字节没能取走（被覆盖，或 HAL 错误后按策略丢弃）；
 *              此时调用方必须重置帧解析器并计数，再处理本次返回的字节
 * 返回本次写入 dst 的字节数。
 */
uint32_t UartRxPort_Drain(uint8_t *dst, uint32_t capacity, uint32_t *lost);

typedef struct
{
    uint32_t hal_errors;      /* HAL 报告的 UART 错误次数 */
    uint32_t overrun_bytes;   /* DMA 绕圈超过消费者、已被覆盖的字节数 */
    uint32_t discarded_bytes; /* HAL 错误后按策略丢弃的未取字节数 */
    uint32_t start_failures;  /* 武装接收失败次数（失败即收不到数据，必须可见） */
} UartRxPortDiag_t;

/* 调试器与后续遥测只读快照；诊断没有控制权（ADR-012）。 */
void UartRxPort_GetDiagnostics(UartRxPortDiag_t *out);

#endif /* APP_USER_SERVICE_UART_RX_PORT_H */
