/* CRC-16/CCITT-FALSE纯C字节校验。 */
#ifndef SHARED_CODEC_CRC16_CCITT_H
#define SHARED_CODEC_CRC16_CCITT_H

#include <stdint.h>

/* CRC-16/CCITT-FALSE：poly=0x1021、init=0xFFFF、不反射、结果不取反
 * 用途：消息协议帧的传输校验（shared/protocol/frame.c）
 * 校验值：对 ASCII "123456789" 应得 0x29B1（上位机工具 --selfcheck 会验证同一值）
 */

#define CRC16_CCITT_INIT 0xFFFFu

uint16_t Crc16Ccitt_Update(uint16_t crc, const uint8_t *data, uint32_t length);
uint16_t Crc16Ccitt_Compute(const uint8_t *data, uint32_t length);

#endif /* SHARED_CODEC_CRC16_CCITT_H */
