#include "uart_rx_port.h"

#include <string.h>

#include "usart.h"

#include "FreeRTOS.h"
#include "task.h"

/* 必须是 2 的幂：圈内回绕用掩码算。
 * 512B 在 115200 下约能缓冲 44ms、921600 下约 5.6ms 的连续线路数据；APP 侧最长帧只有
 * 几十字节（PING 能力 20B，P5.2b 状态响应约 50B），单帧级余量仍然充足。
 * 921600 下连续多帧的余量只剩八分之一，已经小于 PROTO_PARAM_UART_TX_SUBMIT_WAIT_MS 的默认 10ms：
 * 那一档要不要改等待时间、或把本缓冲加大，按 A 板交接做上板溢出/重发实测再定。 */
#define UART_RX_PORT_BYTES 512u
#define UART_RX_PORT_MASK  (UART_RX_PORT_BYTES - 1u)

static uint8_t s_buffer[UART_RX_PORT_BYTES];

static TaskHandle_t              s_notify_task;
static volatile uint32_t         s_total;     /* ISR：DMA 已写入的累计字节数 */
static volatile uint16_t         s_position;  /* ISR：上一次事件时的圈内写入偏移 */
static volatile uint32_t         s_discard;   /* ISR：置位表示消费者必须丢弃未取字节 */
static volatile UartRxPortDiag_t s_diag;

static uint32_t s_read_total;                 /* 消费者私有：已取走的累计字节数 */

static void UartRxPort_NotifyFromISR(void)
{
    BaseType_t woken = pdFALSE;

    if (s_notify_task != 0)
    {
        (void)vTaskNotifyGiveFromISR(s_notify_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* 循环模式下 HAL 给的偏移在一圈内单调递增，满一圈回调里的 Size == UART_RX_PORT_BYTES，
 * 等价于偏移 0（HAL 的实现保证：IDLE 给 SIZE-NDTR，半传输给 SIZE/2，全传输给 SIZE）。 */
static void UartRxPort_OnPosition(uint16_t position)
{
    uint16_t current = (uint16_t)(position & UART_RX_PORT_MASK);

    s_total += (uint32_t)((current - s_position) & UART_RX_PORT_MASK);
    s_position = current;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if ((huart != 0) && (huart->Instance == UART7))
    {
        UartRxPort_OnPosition(Size);
        UartRxPort_NotifyFromISR();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((huart != 0) && (huart->Instance == UART7))
    {
        s_diag.hal_errors += 1u;

        /* 错误时 HAL 已经结束本次接收并中止 DMA（DMA 接收下任何 UART 错误都按阻塞
         * 错误处理），不重新武装就等于永久变聋。错误前后的字节不可信：置丢弃标志，
         * 由消费者跳过本圈残字节并重置解析器。 */
        s_discard = 1u;
        if (HAL_UARTEx_ReceiveToIdle_DMA(&huart7, s_buffer, UART_RX_PORT_BYTES) != HAL_OK)
        {
            s_diag.start_failures += 1u;
        }
        /* 重新武装后 DMA 从圈内 0 开始写，而消费者用 (s_read_total & MASK) 定位：
         * s_total 必须一起落到圈边界，否则错误之后消费者会一直读到"写指针前面"的空白。
         * 现象（2026-09-25 上板实测）：字节照进、解析器只收到 0x00、frames_ok 恒 0、
         * 残帧超时每 2 秒 +1，链路静默且**不自恢复**，复位才好。
         * 零头由 s_discard 让消费者对齐掉，计入 discarded_bytes。 */
        s_total = (s_total + ((uint32_t)UART_RX_PORT_BYTES - 1u))
                  & ~((uint32_t)UART_RX_PORT_BYTES - 1u);
        s_position = 0u;   /* 重新武装后 NDTR 复位，偏移从 0 开始 */

        UartRxPort_NotifyFromISR();
    }
}

void UartRxPort_Init(void)
{
    s_notify_task = xTaskGetCurrentTaskHandle();
    s_total       = 0u;
    s_position    = 0u;
    s_read_total  = 0u;
    s_discard     = 0u;
    (void)memset((void *)&s_diag, 0, sizeof(s_diag));

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart7, s_buffer, UART_RX_PORT_BYTES) != HAL_OK)
    {
        s_diag.start_failures += 1u;
    }
}

uint32_t UartRxPort_Drain(uint8_t *dst, uint32_t capacity, uint32_t *lost)
{
    uint32_t overrun  = 0u;
    uint32_t discard  = 0u;
    uint32_t total;
    uint32_t available;
    uint32_t count;

    if (lost != 0)
    {
        *lost = 0u;
    }
    if ((dst == 0) || (capacity == 0u))
    {
        return 0u;
    }

    if (s_discard != 0u)
    {
        s_discard = 0u;
        discard      = s_total - s_read_total;
        s_read_total = s_total;
    }

    total     = s_total;
    available = total - s_read_total;
    if (available > UART_RX_PORT_BYTES)
    {
        /* 生产者绕圈超过了消费者：最旧的字节已被覆盖，只能丢。
         * 判定放在下一轮，所以 lost 报的是"上一轮之后被覆盖的量"。 */
        overrun      = available - UART_RX_PORT_BYTES;
        s_read_total = total - UART_RX_PORT_BYTES;
        available    = UART_RX_PORT_BYTES;
    }

    if (available > capacity)
    {
        available = capacity;
    }

    count = available;
    while (count != 0u)
    {
        uint32_t index = s_read_total & UART_RX_PORT_MASK;
        uint32_t run   = UART_RX_PORT_BYTES - index;

        if (run > count)
        {
            run = count;
        }
        (void)memcpy(dst, &s_buffer[index], run);
        dst += run;
        s_read_total += run;
        count -= run;
    }

    if (overrun != 0u)
    {
        s_diag.overrun_bytes += overrun;
    }
    if (discard != 0u)
    {
        s_diag.discarded_bytes += discard;
    }
    if (lost != 0)
    {
        *lost = overrun + discard;
    }

    return available;
}

void UartRxPort_GetDiagnostics(UartRxPortDiag_t *out)
{
    if (out != 0)
    {
        taskENTER_CRITICAL();
        (void)memcpy(out, (const void *)&s_diag, sizeof(*out));
        taskEXIT_CRITICAL();
    }
}
