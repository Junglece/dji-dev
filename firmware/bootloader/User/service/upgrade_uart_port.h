/* Bootloader USART1字节环形缓冲，不解析协议。 */
#ifndef BOOTLOADER_USER_SERVICE_UPGRADE_UART_PORT_H
#define BOOTLOADER_USER_SERVICE_UPGRADE_UART_PORT_H

#include <stdint.h>

/* USART1字节端口：ISR写入单生产者/单消费者环形缓冲，主循环取走字节。
 * 不操作帧解析器、升级阶段或Flash；接收重挂仍使用现有HAL中断接收路径。 */

typedef enum
{
    UPGRADE_UART_FAULT_NONE     = 0u,
    UPGRADE_UART_FAULT_RX_ERROR = 1u << 0,
    UPGRADE_UART_FAULT_OVERFLOW = 1u << 1
} UpgradeUartFault_e;

void     UpgradeUart_Init(void);
int      UpgradeUart_ReadByte(uint8_t *out_byte);  /* 1=读到一个字节，0=当前为空 */
uint32_t UpgradeUart_TakeFaults(void);              /* 读取并清除 ISR 记录的故障位 */
void     UpgradeUart_DiscardRx(void);               /* 丢弃故障帧遗留的待处理字节 */
int      UpgradeUart_Send(const uint8_t *data, uint16_t length);

#endif /* BOOTLOADER_USER_SERVICE_UPGRADE_UART_PORT_H */
