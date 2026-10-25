/* Bootloader USART1字节环形缓冲，不解析协议。 */
#include "upgrade_uart_port.h"

#include "usart.h"

#include "stm32f4xx_hal.h"

#define UPGRADE_UART_RX_RING_BYTES 256u
#define UPGRADE_UART_TX_TIMEOUT_MS 200u

static UART_HandleTypeDef *s_uart;
static uint8_t             s_rx_byte;
static uint8_t             s_rx_ring[UPGRADE_UART_RX_RING_BYTES];
static volatile uint16_t   s_rx_head;
static volatile uint16_t   s_rx_tail;
static volatile uint32_t   s_faults;

/* 绑定USART1并开始单字节中断接收。 */
void UpgradeUart_Init(void)
{
    s_uart    = &huart1;
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_faults  = UPGRADE_UART_FAULT_NONE;

    (void)HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1u);
}

/* 从RX环形缓冲取一个字节，空时返回0。 */
int UpgradeUart_ReadByte(uint8_t *out_byte)
{
    if ((out_byte == 0) || (s_rx_tail == s_rx_head))
    {
        return 0;
    }

    *out_byte = s_rx_ring[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1u) % UPGRADE_UART_RX_RING_BYTES);
    return 1;
}

/* 短关中断取走并清除串口故障位。 */
uint32_t UpgradeUart_TakeFaults(void)
{
    uint32_t faults;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    faults   = s_faults;
    s_faults = UPGRADE_UART_FAULT_NONE;
    if (primask == 0u)
    {
        __enable_irq();
    }
    return faults;
}

/* 短关中断丢弃全部尚未处理字节。 */
void UpgradeUart_DiscardRx(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    s_rx_tail = s_rx_head;
    if (primask == 0u)
    {
        __enable_irq();
    }
}

/* 同步发送应答字节，HAL超时或错误返回0。 */
int UpgradeUart_Send(const uint8_t *data, uint16_t length)
{
    if ((s_uart == 0) || (data == 0) || (length == 0u))
    {
        return 0;
    }
    return (HAL_UART_Transmit(s_uart, (uint8_t *)data, length,
                              UPGRADE_UART_TX_TIMEOUT_MS) == HAL_OK) ? 1 : 0;
}

/* USART1 RX中断写入环形缓冲并重挂下一字节接收。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint16_t next;

    if (huart != s_uart)
    {
        return;
    }

    next = (uint16_t)((s_rx_head + 1u) % UPGRADE_UART_RX_RING_BYTES);
    if (next != s_rx_tail)
    {
        s_rx_ring[s_rx_head] = s_rx_byte;
        s_rx_head = next;
    }
    else
    {
        /* 锁步协议下不应发生；记录事实即可。主循环会重置当前残帧，主机重发。 */
        s_faults |= UPGRADE_UART_FAULT_OVERFLOW;
    }

    (void)HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1u);
}

/* 记录UART接收错误并沿现有HAL路径重新挂接，不操作解析器。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_uart)
    {
        return;
    }

    /* HAL 已结束本次接收，必须在 ISR 内立即重挂；解析器留给主循环处理。 */
    s_faults |= UPGRADE_UART_FAULT_RX_ERROR;
    (void)HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1u);
}
