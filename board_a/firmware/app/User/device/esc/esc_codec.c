#include "esc_codec.h"

int EscCodec_DecodeCommand(const uint8_t data[8], uint8_t dlc, uint16_t out_us[PROTO_ESC_PER_FRAME])
{
    uint8_t index;

    if ((data == 0) || (out_us == 0) || (dlc != PROTO_ESC_CMD_FRAME_BYTES))
    {
        return 0;
    }
    for (index = 0u; index < PROTO_ESC_PER_FRAME; ++index)
    {
        out_us[index] = (uint16_t)((uint16_t)data[index * 2u] |
                                   ((uint16_t)data[(index * 2u) + 1u] << 8));
    }
    return 1;
}

int EscCodec_ClampPulse(uint16_t *pulse_us, uint16_t min_us, uint16_t max_us)
{
    if (pulse_us == 0)
    {
        return 0;
    }
    if (*pulse_us < min_us)
    {
        *pulse_us = min_us;
        return 1;
    }
    if (*pulse_us > max_us)
    {
        *pulse_us = max_us;
        return 1;
    }
    return 0;
}

void EscCodec_EncodeFeedback(const uint16_t actual_us[PROTO_ESC_PER_FRAME], uint8_t out_data[8])
{
    uint8_t index;

    if ((actual_us == 0) || (out_data == 0))
    {
        return;
    }
    for (index = 0u; index < PROTO_ESC_PER_FRAME; ++index)
    {
        /* i16 = 脉宽 − 1500：1500（停）编码成 0，正负号直接表示转向。 */
        int16_t offset = (int16_t)((int32_t)actual_us[index] - (int32_t)PROTO_ESC_PULSE_CENTER_US);
        uint16_t bits  = (uint16_t)offset;

        out_data[index * 2u]        = (uint8_t)(bits & 0xFFu);
        out_data[(index * 2u) + 1u] = (uint8_t)((bits >> 8) & 0xFFu);
    }
}
