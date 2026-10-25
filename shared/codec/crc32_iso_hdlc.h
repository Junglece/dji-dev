/* CRC-32/ISO-HDLC纯C增量校验。 */
#ifndef SHARED_CODEC_CRC32_ISO_HDLC_H
#define SHARED_CODEC_CRC32_ISO_HDLC_H

#include <stddef.h>
#include <stdint.h>

/* CRC-32/ISO-HDLC：poly=0x04C11DB7, init=0xFFFFFFFF, refin/refout=true, xorout=0xFFFFFFFF */
#define CRC32_ISO_HDLC_INIT    0xFFFFFFFFu
#define CRC32_ISO_HDLC_XOROUT  0xFFFFFFFFu

typedef struct
{
    uint32_t state;
} Crc32IsoHdlc_t;

void     Crc32IsoHdlc_Init(Crc32IsoHdlc_t *ctx);
void     Crc32IsoHdlc_Update(Crc32IsoHdlc_t *ctx, const uint8_t *data, size_t len);
uint32_t Crc32IsoHdlc_Final(const Crc32IsoHdlc_t *ctx);
uint32_t Crc32IsoHdlc_Compute(const uint8_t *data, size_t len);

#endif /* SHARED_CODEC_CRC32_ISO_HDLC_H */
