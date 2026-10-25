#include "can_raw_slot.h"

#include <string.h>

#include "stm32f4xx.h"

#define CAN_RAW_READ_ATTEMPTS 2u

void CanRawSlot_Reset(CanRawSlot_t *slot)
{
    if (slot != 0)
    {
        (void)memset(slot, 0, sizeof(*slot));
    }
}

void CanRawSlot_WriteFromISR(CanRawSlot_t *slot,
                             uint8_t       bus,
                             uint16_t      std_id,
                             uint8_t       dlc,
                             const uint8_t data[8],
                             uint32_t      rx_timestamp_us)
{
    uint32_t next_sequence;

    if ((slot == 0) || (data == 0) || (dlc > 8u))
    {
        return;
    }

    if ((slot->initialized != 0u) && (slot->sequence != slot->consumed_sequence))
    {
        slot->overwritten += 1u;
    }
    next_sequence = slot->sequence + 1u;

    slot->guard += 1u;
    __DMB();
    slot->frame.rx_timestamp_us = rx_timestamp_us;
    slot->frame.sequence        = next_sequence;
    slot->frame.overwritten     = slot->overwritten;
    slot->frame.std_id          = std_id;
    slot->frame.bus             = bus;
    slot->frame.dlc             = dlc;
    (void)memset(slot->frame.data, 0, sizeof(slot->frame.data));
    (void)memcpy(slot->frame.data, data, dlc);
    slot->sequence     = next_sequence;
    slot->initialized = 1u;
    __DMB();
    slot->guard += 1u;
}

bool CanRawSlot_ReadChanged(CanRawSlot_t *slot, uint32_t *last_sequence, CanRawFrame_t *out)
{
    CanRawFrame_t staging;
    uint32_t      attempt;

    if ((slot == 0) || (last_sequence == 0) || (out == 0) || (slot->initialized == 0u))
    {
        return false;
    }

    for (attempt = 0u; attempt < CAN_RAW_READ_ATTEMPTS; ++attempt)
    {
        uint32_t before = slot->guard;

        if ((before & 1u) != 0u)
        {
            continue;
        }
        __DMB();
        (void)memcpy(&staging, &slot->frame, sizeof(staging));
        __DMB();
        if ((slot->guard == before) && ((before & 1u) == 0u))
        {
            if (staging.sequence == *last_sequence)
            {
                return false;
            }
            (void)memcpy(out, &staging, sizeof(*out));
            *last_sequence          = staging.sequence;
            slot->consumed_sequence = staging.sequence;
            return true;
        }
    }
    return false;
}
