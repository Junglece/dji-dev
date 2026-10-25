#ifndef BOOTLOADER_USER_SERVICE_UPGRADE_UART_PORT_H
#define BOOTLOADER_USER_SERVICE_UPGRADE_UART_PORT_H

#include <stdint.h>

/* Bootloader 升级串口端口（固定绑定 CubeMX 生成的 UART7（A 板 PE7=RX/PE8=TX，J42 USER串口））。
 *
 * 本模块只负责字节搬运：
 *   UART7 中断 -> SPSC 环形缓冲 -> UpgradeUart_ReadByte()
 * 它不认识协议帧、升级阶段或 Flash。中断只修改本模块自己的状态，协议解析器
 * 始终由主循环独占，避免 ISR 与 UpgradeSession_Poll() 并发修改同一对象。
 */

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
