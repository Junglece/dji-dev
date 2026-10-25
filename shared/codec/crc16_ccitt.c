/* CRC-16/CCITT-FALSE纯C字节校验。 */
#include "crc16_ccitt.h"

#define CRC16_CCITT_POLY 0x1021u

/* 以指定CRC状态更新一段字节。 */
uint16_t Crc16Ccitt_Update(uint16_t crc, const uint8_t *data, uint32_t length)
{
    uint32_t i;
    uint8_t  bit;

    for (i = 0u; i < length; ++i)
    {
        crc = (uint16_t)(crc ^ (uint16_t)((uint16_t)data[i] << 8));
        for (bit = 0u; bit < 8u; ++bit)
        {
            if ((crc & 0x8000u) != 0u)
            {
                crc = (uint16_t)((uint16_t)(crc << 1) ^ CRC16_CCITT_POLY);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* 从CCITT-FALSE初值计算一段字节的CRC16。 */
uint16_t Crc16Ccitt_Compute(const uint8_t *data, uint32_t length)
{
    return Crc16Ccitt_Update(CRC16_CCITT_INIT, data, length);
}
