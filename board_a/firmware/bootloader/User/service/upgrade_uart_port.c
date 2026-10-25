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

void UpgradeUart_Init(void)
{
    s_uart    = &huart7;
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_faults  = UPGRADE_UART_FAULT_NONE;

    (void)HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1u);
}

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

int UpgradeUart_Send(const uint8_t *data, uint16_t length)
{
    if ((s_uart == 0) || (data == 0) || (length == 0u))
    {
        return 0;
    }
    return (HAL_UART_Transmit(s_uart, (uint8_t *)data, length,
                              UPGRADE_UART_TX_TIMEOUT_MS) == HAL_OK) ? 1 : 0;
}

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
