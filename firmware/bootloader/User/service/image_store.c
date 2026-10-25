/* 单槽APP升级存储，首块暂存、完整校验后最后写入MSP。 */
#include "image_store.h"

#include "app_image_layout.h"
#include "app_verify.h"
#include "bytes.h"
#include "crc32_iso_hdlc.h"
#include "flash_port.h"
#include "protocol_ids.h"

typedef struct
{
    uint32_t image_size;
    uint32_t next_offset;
    uint32_t first_block_bytes;
    uint8_t  first_block_valid;
    uint8_t  first_block[PROTO_OTA_BLOCK_BYTES];
} ImageStoreContext_t;

static ImageStoreContext_t s_store;

/* 清本轮RAM传输上下文，不擦Flash。 */
void ImageStore_Reset(void)
{
    s_store.image_size        = 0u;
    s_store.next_offset       = 0u;
    s_store.first_block_bytes = 0u;
    s_store.first_block_valid = 0u;
}

/* 返回下一块应写入的镜像字节偏移。 */
uint32_t ImageStore_NextOffset(void)
{
    return s_store.next_offset;
}

/* 仅擦除声明镜像覆盖到的APP扇区。 */
static int ImageStore_EraseUsedSectors(uint32_t image_size)
{
    uint32_t first = FlashPort_GetSector(APP_IMAGE_BASE_ADDR);
    uint32_t last  = FlashPort_GetSector((APP_IMAGE_BASE_ADDR + image_size) - 1u);
    uint32_t sector;

    if ((first == 0xFFFFFFFFu) || (last == 0xFFFFFFFFu) || (last < first) ||
        (first < FLASH_PORT_APP_FIRST_SECTOR) || (last > FLASH_PORT_APP_LAST_SECTOR))
    {
        return 0;
    }

    for (sector = first; sector <= last; ++sector)
    {
        if (FlashPort_EraseSector(sector) != FLASH_PORT_OK)
        {
            return 0;
        }
    }
    return 1;
}

/* 校验镜像长度并同步擦除对应APP扇区，准备新传输。 */
ImageStoreResult_e ImageStore_Begin(uint32_t image_size)
{
    ImageStore_Reset();

    if ((image_size < APP_IMAGE_MIN_BYTES) || (image_size > APP_IMAGE_MAX_BYTES) ||
        ((image_size & 3u) != 0u) ||
        (FlashPort_IsAppAddress(APP_IMAGE_BASE_ADDR, image_size) == 0))
    {
        return IMAGE_STORE_ERR_SIZE;
    }

    s_store.image_size = image_size;
    if (ImageStore_EraseUsedSectors(image_size) == 0)
    {
        ImageStore_Reset();
        return IMAGE_STORE_ERR_ERASE;
    }
    return IMAGE_STORE_OK;
}

/* 比较重发首块与暂存在RAM的首块内容。 */
static int ImageStore_FirstBlockMatches(const uint8_t *payload, uint32_t length)
{
    uint32_t i;

    if ((s_store.first_block_valid == 0u) ||
        (length != s_store.first_block_bytes))
    {
        return 0;
    }
    for (i = 0u; i < length; ++i)
    {
        if (s_store.first_block[i] != payload[i])
        {
            return 0;
        }
    }
    return 1;
}

/* 将首块留在RAM，暂不写入启动向量。 */
static void ImageStore_StageFirstBlock(const uint8_t *payload, uint32_t length)
{
    uint32_t i;

    for (i = 0u; i < length; ++i)
    {
        s_store.first_block[i] = payload[i];
    }
    s_store.first_block_bytes = length;
    s_store.first_block_valid = 1u;
}

/* 顺序写入并读回普通块；首块暂存，重发块只比对不推进偏移。 */
ImageStoreResult_e ImageStore_Write(uint32_t offset, const uint8_t *payload,
                                    uint32_t length)
{
    uint32_t address;

    if ((payload == 0) || (length == 0u) || ((length & 3u) != 0u) ||
        (length > PROTO_OTA_BLOCK_BYTES) || ((offset & 3u) != 0u))
    {
        return IMAGE_STORE_ERR_SIZE;
    }
    if ((s_store.image_size == 0u) || (offset > s_store.next_offset) ||
        ((offset + length) < offset) || ((offset + length) > s_store.image_size))
    {
        return IMAGE_STORE_ERR_OFFSET;
    }

    address = APP_IMAGE_BASE_ADDR + offset;
    if (offset < s_store.next_offset)
    {
        int same;

        if (offset == 0u)
        {
            same = ImageStore_FirstBlockMatches(payload, length);
        }
        else
        {
            same = (FlashPort_Verify(address, payload, length) == FLASH_PORT_OK) ? 1 : 0;
        }
        return (same != 0) ? IMAGE_STORE_OK : IMAGE_STORE_ERR_CONFLICT;
    }

    if (offset == 0u)
    {
        /* 初始 SP 是提交点：首块先留在 RAM，直到整镜像复核成功。 */
        ImageStore_StageFirstBlock(payload, length);
    }
    else if ((FlashPort_Program(address, payload, length) != FLASH_PORT_OK) ||
             (FlashPort_Verify(address, payload, length) != FLASH_PORT_OK))
    {
        return IMAGE_STORE_ERR_PROGRAM;
    }

    s_store.next_offset += length;
    return IMAGE_STORE_OK;
}

/* 用“RAM 首块 + Flash 其余”重算整镜像 CRC32；此时初始 SP 仍是擦除态。 */
static uint32_t ImageStore_ReconcileCrc32(void)
{
    Crc32IsoHdlc_t crc_ctx;

    Crc32IsoHdlc_Init(&crc_ctx);
    Crc32IsoHdlc_Update(&crc_ctx, s_store.first_block,
                        (size_t)s_store.first_block_bytes);
    Crc32IsoHdlc_Update(&crc_ctx,
                        (const uint8_t *)(APP_IMAGE_BASE_ADDR + s_store.first_block_bytes),
                        (size_t)(s_store.image_size - s_store.first_block_bytes));
    return Crc32IsoHdlc_Final(&crc_ctx);
}

/* 先写首块剩余字节，最后写初始 SP——SP 是单槽 OTA 的原子提交点。 */
static int ImageStore_CommitFirstBlock(void)
{
    if (s_store.first_block_bytes > 4u)
    {
        if ((FlashPort_Program(APP_IMAGE_BASE_ADDR + 4u, &s_store.first_block[4],
                               s_store.first_block_bytes - 4u) != FLASH_PORT_OK) ||
            (FlashPort_Verify(APP_IMAGE_BASE_ADDR + 4u, &s_store.first_block[4],
                              s_store.first_block_bytes - 4u) != FLASH_PORT_OK))
        {
            return 0;
        }
    }
    if ((FlashPort_Program(APP_IMAGE_BASE_ADDR, &s_store.first_block[0], 4u) != FLASH_PORT_OK) ||
        (FlashPort_Verify(APP_IMAGE_BASE_ADDR, &s_store.first_block[0], 4u) != FLASH_PORT_OK))
    {
        return 0;
    }
    return 1;
}

/* 复核完整长度、CRC和向量，最后写MSP并复核Flash镜像。 */
ImageStoreResult_e ImageStore_Finalize(uint32_t expected_crc32,
                                       uint32_t *out_actual_crc32)
{
    uint32_t           actual = 0u;
    uint32_t           reset_handler;
    AppVerify_Result_e verify_result;

    if (out_actual_crc32 != 0)
    {
        *out_actual_crc32 = 0u;
    }
    if ((s_store.image_size == 0u) ||
        (s_store.next_offset != s_store.image_size) ||
        (s_store.first_block_valid == 0u) ||
        (s_store.first_block_bytes < 4u) ||
        (s_store.first_block_bytes > s_store.image_size))
    {
        return IMAGE_STORE_ERR_SIZE;
    }

    actual = ImageStore_ReconcileCrc32();
    if (actual != expected_crc32)
    {
        if (out_actual_crc32 != 0)
        {
            *out_actual_crc32 = actual;
        }
        return IMAGE_STORE_ERR_CRC32;
    }

    reset_handler = (s_store.first_block_bytes >= 8u)
                        ? Bytes_GetU32(&s_store.first_block[4])
                        : *(const volatile uint32_t *)(APP_IMAGE_BASE_ADDR + 4u);
    if ((AppVerify_IsValidMsp(Bytes_GetU32(&s_store.first_block[0])) == 0) ||
        (AppVerify_IsValidResetHandler(reset_handler, s_store.image_size) == 0))
    {
        return IMAGE_STORE_ERR_VECTOR;
    }
    if (ImageStore_CommitFirstBlock() == 0)
    {
        return IMAGE_STORE_ERR_PROGRAM;
    }

    verify_result = AppVerify_CheckImage(s_store.image_size, expected_crc32, &actual);
    if (out_actual_crc32 != 0)
    {
        *out_actual_crc32 = actual;
    }
    switch (verify_result)
    {
        case APP_VERIFY_OK:
            return IMAGE_STORE_OK;
        case APP_VERIFY_ERR_IMAGE_CRC:
            return IMAGE_STORE_ERR_CRC32;
        case APP_VERIFY_ERR_MSP:
        case APP_VERIFY_ERR_RESET_VECTOR:
            return IMAGE_STORE_ERR_VECTOR;
        case APP_VERIFY_ERR_BOUNDS:
            return IMAGE_STORE_ERR_SIZE;
        case APP_VERIFY_ERR_FLASH_READ:
        default:
            return IMAGE_STORE_ERR_PROGRAM;
    }
}
