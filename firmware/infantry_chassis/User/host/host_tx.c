/* 协议帧编码及事务发送策略；硬件发送由公共UART完成。 */
#include "host_tx.h"
#include "board/board_uart.h"
#include "host_parameters.h"
#include "frame.h"
#include "FreeRTOS.h"
#include "task.h"

static uint32_t s_rejected;
/* 校验UART队列的载荷容量，拒绝时不提交半帧。 */
static uint16_t HostTx_Encode(uint8_t bytes[UART_TX_MAX_BYTES], uint8_t msg_id,
                              uint8_t status, uint16_t seq, uint32_t op_id, uint32_t value,
                              const uint8_t *payload, uint16_t length)
{
    if (length > UART_TX_MAX_BYTES - PROTO_HEADER_BYTES - PROTO_CRC_BYTES ||
        (length != 0u && !payload))
    {
        taskENTER_CRITICAL();
        ++s_rejected;
        taskEXIT_CRITICAL();
        return 0u;
    }
    return Frame_Build(bytes, msg_id, status, seq, op_id, value, payload, length);
}
/* 事务响应按本APP活动配置选择最多等待多久。 */
int HostTx_SubmitTransaction(uint8_t msg_id, uint8_t status, uint16_t seq,
                             uint32_t op_id, uint32_t value,
                             const uint8_t *payload, uint16_t length)
{
    uint8_t bytes[UART_TX_MAX_BYTES];
    uint16_t total = HostTx_Encode(bytes, msg_id, status, seq, op_id, value, payload, length);
    return total && UartTx_Submit(bytes, total,
                                  HostParameters_GetU32(PROTO_PARAM_UART_TX_SUBMIT_WAIT_MS));
}
/* 遥测不读取事务等待配置，控制任务不会等串口。 */
int HostTx_TrySubmit(uint8_t msg_id, uint8_t status, uint16_t seq,
                     uint32_t op_id, uint32_t value,
                     const uint8_t *payload, uint16_t length)
{
    uint8_t bytes[UART_TX_MAX_BYTES];
    uint16_t total = HostTx_Encode(bytes, msg_id, status, seq, op_id, value, payload, length);
    return total && UartTx_Submit(bytes, total, 0u);
}
/* 复位前响应必须等待硬件完成，队列入队不等于发送完成。 */
int HostTx_SubmitAndFlush(uint8_t msg_id, uint8_t status, uint16_t seq,
                          uint32_t op_id, uint32_t value,
                          const uint8_t *payload, uint16_t length, uint32_t timeout_ms)
{
    uint8_t bytes[UART_TX_MAX_BYTES];
    uint16_t total = HostTx_Encode(bytes, msg_id, status, seq, op_id, value, payload, length);
    return total && UartTx_SubmitAndWait(bytes, total,
                                        HostParameters_GetU32(PROTO_PARAM_UART_TX_SUBMIT_WAIT_MS),
                                        timeout_ms);
}
/* 只读编码拒绝计数，计数不影响业务。 */
uint32_t HostTx_GetRejectedCount(void)
{
    uint32_t count;
    taskENTER_CRITICAL();
    count = s_rejected;
    taskEXIT_CRITICAL();
    return count;
}
