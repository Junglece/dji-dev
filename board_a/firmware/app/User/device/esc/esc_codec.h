#ifndef APP_USER_DEVICE_ESC_ESC_CODEC_H
#define APP_USER_DEVICE_ESC_ESC_CODEC_H

#include <stdint.h>

#include "esc_messages.h"

/* CAN1 电调帧的纯编解码：不碰 HAL、不碰句柄，可在主机侧单独测。
 * 只做"字节 <-> 微秒"，范围钳位由调用方给上下限（参数来自 RAM Config）。 */

/* 0x130/0x131：8 字节小端 u16 -> 4 路脉宽 µs。
 * 返回 1 = 接受；0 = 拒绝（dlc != 8 或指针为空），out 不变。 */
int EscCodec_DecodeCommand(const uint8_t data[8], uint8_t dlc, uint16_t out_us[PROTO_ESC_PER_FRAME]);

/* 把脉宽钳到 [min_us, max_us]。返回 1 表示发生了钳位（调用方据此计 clamp_count）。 */
int EscCodec_ClampPulse(uint16_t *pulse_us, uint16_t min_us, uint16_t max_us);

/* 0x132/0x133：4 路实际脉宽 -> 8 字节小端 i16（脉宽 − 1500）。 */
void EscCodec_EncodeFeedback(const uint16_t actual_us[PROTO_ESC_PER_FRAME], uint8_t out_data[8]);

#endif /* APP_USER_DEVICE_ESC_ESC_CODEC_H */
