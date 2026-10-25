/* CRC-32/ISO-HDLC纯C增量校验。 */
#include "crc32_iso_hdlc.h"

/* 初始化ISO-HDLC CRC32状态。 */
void Crc32IsoHdlc_Init(Crc32IsoHdlc_t *ctx)
{
    ctx->state = CRC32_ISO_HDLC_INIT;
}

/* 将一段字节追加到CRC32状态。 */
void Crc32IsoHdlc_Update(Crc32IsoHdlc_t *ctx, const uint8_t *data, size_t len)
{
    uint32_t crc = ctx->state;

    for (size_t i = 0u; i < len; ++i)
    {
        crc ^= (uint32_t)data[i];
        for (uint32_t bit = 0u; bit < 8u; ++bit)
        {
            if ((crc & 1u) != 0u)
            {
                crc = (crc >> 1) ^ 0xEDB88320u;   /* 反向多项式（refin/refout=true 的等价写法） */
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    ctx->state = crc;
}

/* 取最终异或后的CRC32，不修改上下文。 */
uint32_t Crc32IsoHdlc_Final(const Crc32IsoHdlc_t *ctx)
{
    return ctx->state ^ CRC32_ISO_HDLC_XOROUT;
}

/* 一次性计算完整字节区间的CRC32。 */
uint32_t Crc32IsoHdlc_Compute(const uint8_t *data, size_t len)
{
    Crc32IsoHdlc_t ctx;
    Crc32IsoHdlc_Init(&ctx);
    Crc32IsoHdlc_Update(&ctx, data, len);
    return Crc32IsoHdlc_Final(&ctx);
}
