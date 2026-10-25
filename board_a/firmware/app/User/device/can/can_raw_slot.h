#ifndef APP_USER_DEVICE_CAN_RAW_SLOT_H
#define APP_USER_DEVICE_CAN_RAW_SLOT_H

#include <stdbool.h>
#include <stdint.h>

/* CAN ISR -> Parser 的专用最新值槽。
 * 它不是正式 Blackboard：ISR 可以覆盖同一 Route 的旧帧，Parser 只取最新完整帧。 */
typedef struct
{
    uint32_t rx_timestamp_us;
    uint32_t sequence;
    uint32_t overwritten;
    uint16_t std_id;
    uint8_t  bus;
    uint8_t  dlc;
    uint8_t  data[8];
} CanRawFrame_t;

typedef struct
{
    volatile uint32_t guard;
    volatile uint32_t initialized;
    volatile uint32_t sequence;
    volatile uint32_t consumed_sequence;
    volatile uint32_t overwritten;
    CanRawFrame_t     frame;
} CanRawSlot_t;

#define CAN_RAW_SLOT_INITIALIZER { 0u }

void CanRawSlot_Reset(CanRawSlot_t *slot);

/* 只从 CAN RX ISR 调用。data 必须至少有 dlc 字节，dlc 不得大于 8。 */
void CanRawSlot_WriteFromISR(CanRawSlot_t *slot,
                             uint8_t       bus,
                             uint16_t      std_id,
                             uint8_t       dlc,
                             const uint8_t data[8],
                             uint32_t      rx_timestamp_us);

/* Parser 任务调用。没有新帧或两次都撞上写入时返回 false，out 保持不变。 */
bool CanRawSlot_ReadChanged(CanRawSlot_t *slot, uint32_t *last_sequence, CanRawFrame_t *out);

#endif /* APP_USER_DEVICE_CAN_RAW_SLOT_H */
