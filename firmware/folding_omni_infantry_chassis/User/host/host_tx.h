/* 协议帧编码及事务发送策略；硬件发送由公共UART完成。 */
#ifndef HOST_TX_H
#define HOST_TX_H
#include <stdint.h>

/* 主机协议发送出口：编码帧信封，再交给公共UART字节队列。 */
int HostTx_SubmitTransaction(uint8_t msg_id, uint8_t status, uint16_t seq,
                             uint32_t op_id, uint32_t value,
                             const uint8_t *payload, uint16_t length);
/* 控制任务遥测专用：完全非阻塞，队满直接返回0。 */
int HostTx_TrySubmit(uint8_t msg_id, uint8_t status, uint16_t seq,
                     uint32_t op_id, uint32_t value,
                     const uint8_t *payload, uint16_t length);
/* OTA响应：编码后等本项UART发送完成；超时/错误返回0。 */
int HostTx_SubmitAndFlush(uint8_t msg_id, uint8_t status, uint16_t seq,
                          uint32_t op_id, uint32_t value,
                          const uint8_t *payload, uint16_t length, uint32_t timeout_ms);
/* 协议帧超出本APP发送容量的拒绝次数，用于聚合诊断。 */
uint32_t HostTx_GetRejectedCount(void);
#endif
