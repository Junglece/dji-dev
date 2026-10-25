#include "flash_port.h"

#include "app_image_layout.h"
#include "crc32_iso_hdlc.h"

#include "stm32f4xx_hal.h"

typedef struct
{
    uint32_t start;
    uint32_t size;
} FlashPortSector_t;

static const FlashPortSector_t s_sectors[FLASH_PORT_SECTOR_COUNT] =
{
    { 0x08000000u, 16u * 1024u },   /* 0  BL   */
    { 0x08004000u, 16u * 1024u },   /* 1  BL   */
    { 0x08008000u, 16u * 1024u },   /* 2  BL   */
    { 0x0800C000u, 16u * 1024u },   /* 3  当前未分配的保留区 */
    { 0x08010000u, 64u * 1024u },   /* 4  当前未分配的保留区 */
    { 0x08020000u, 128u * 1024u },  /* 5  APP  */
    { 0x08040000u, 128u * 1024u },  /* 6  APP  */
    { 0x08060000u, 128u * 1024u },  /* 7  APP  */
    { 0x08080000u, 128u * 1024u },  /* 8  APP  */
    { 0x080A0000u, 128u * 1024u },  /* 9  APP  */
    { 0x080C0000u, 128u * 1024u },  /* 10 APP  */
    { 0x080E0000u, 128u * 1024u },  /* 11 bank1 APP */
    { 0x08100000u, 16u * 1024u },   /* 12 bank2 APP */
    { 0x08104000u, 16u * 1024u },   /* 13 bank2 APP */
    { 0x08108000u, 16u * 1024u },   /* 14 bank2 APP */
    { 0x0810C000u, 16u * 1024u },   /* 15 bank2 APP */
    { 0x08110000u, 64u * 1024u },   /* 16 bank2 APP */
    { 0x08120000u, 128u * 1024u },  /* 17 bank2 APP */
    { 0x08140000u, 128u * 1024u },  /* 18 bank2 APP */
    { 0x08160000u, 128u * 1024u },  /* 19 bank2 APP */
    { 0x08180000u, 128u * 1024u },  /* 20 bank2 APP */
    { 0x081A0000u, 128u * 1024u },  /* 21 bank2 APP */
    { 0x081C0000u, 128u * 1024u },  /* 22 bank2 APP */
    { 0x081E0000u, 128u * 1024u }   /* 23 bank2 APP，至 Flash 末尾 */
};

#define FLASH_PORT_ERROR_FLAGS \
    (FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | \
     FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR)

static void FlashPort_ClearErrorFlags(void)
{
    __HAL_FLASH_CLEAR_FLAG(FLASH_PORT_ERROR_FLAGS);
}

FlashPortResult_e FlashPort_Unlock(void)
{
    FlashPort_ClearErrorFlags();
    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return FLASH_PORT_ERR_UNLOCK;
    }
    return FLASH_PORT_OK;
}

FlashPortResult_e FlashPort_Lock(void)
{
    if (HAL_FLASH_Lock() != HAL_OK)
    {
        return FLASH_PORT_ERR_LOCK;
    }
    return FLASH_PORT_OK;
}

uint32_t FlashPort_GetSector(uint32_t address)
{
    uint32_t i;

    for (i = 0u; i < FLASH_PORT_SECTOR_COUNT; ++i)
    {
        if ((address >= s_sectors[i].start) &&
            (address < (s_sectors[i].start + s_sectors[i].size)))
        {
            return i;
        }
    }
    return 0xFFFFFFFFu;
}

int FlashPort_IsAppAddress(uint32_t address, uint32_t length)
{
    uint32_t end;

    if (length == 0u)
    {
        return 0;
    }
    end = address + length;
    if (end < address)                                     /* 溢出 */
    {
        return 0;
    }
    if (address < APP_IMAGE_BASE_ADDR)
    {
        return 0;
    }
    if (end > APP_IMAGE_END_ADDR)
    {
        return 0;
    }
    return 1;
}

FlashPortResult_e FlashPort_EraseSector(uint32_t sector)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t sector_error = 0u;

    if ((sector > FLASH_PORT_APP_LAST_SECTOR) || (sector < FLASH_PORT_APP_FIRST_SECTOR))
    {
        return FLASH_PORT_ERR_PARAM;   /* 只允许 APP 区：绝不擦到 BL(0..2) 与保留区(3..4) */
    }
    if (FlashPort_Unlock() != FLASH_PORT_OK)
    {
        return FLASH_PORT_ERR_UNLOCK;
    }

    erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;   /* 2.7-3.6 V，按字编程 */
    erase.Sector       = sector;
    erase.NbSectors    = 1u;

    if (HAL_FLASHEx_Erase(&erase, &sector_error) != HAL_OK)
    {
        (void)FlashPort_Lock();
        return FLASH_PORT_ERR_ERASE;
    }
    if (sector_error != 0xFFFFFFFFu)
    {
        (void)FlashPort_Lock();
        return FLASH_PORT_ERR_ERASE;
    }
    if (FlashPort_Lock() != FLASH_PORT_OK)
    {
        return FLASH_PORT_ERR_LOCK;
    }
    return FLASH_PORT_OK;
}

FlashPortResult_e FlashPort_Program(uint32_t address, const uint8_t *data, uint32_t length)
{
    uint32_t offset;

    if ((data == 0) || (length == 0u))
    {
        return FLASH_PORT_ERR_PARAM;
    }
    if (FlashPort_IsAppAddress(address, length) == 0)   /* 只允许 APP 区 */
    {
        return FLASH_PORT_ERR_RANGE;
    }
    if (((address & 3u) != 0u) || ((length & 3u) != 0u))
    {
        return FLASH_PORT_ERR_ALIGN;                    /* 按 32 位字编程 */
    }
    if (FlashPort_Unlock() != FLASH_PORT_OK)
    {
        return FLASH_PORT_ERR_UNLOCK;
    }

    for (offset = 0u; offset < length; offset += 4u)
    {
        uint32_t word = ((uint32_t)data[offset]) |
                        ((uint32_t)data[offset + 1u] << 8) |
                        ((uint32_t)data[offset + 2u] << 16) |
                        ((uint32_t)data[offset + 3u] << 24);

        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, address + offset, word) != HAL_OK)
        {
            FlashPort_ClearErrorFlags();
            (void)FlashPort_Lock();
            return FLASH_PORT_ERR_PROGRAM;
        }
    }
    if (FlashPort_Lock() != FLASH_PORT_OK)
    {
        return FLASH_PORT_ERR_LOCK;
    }
    return FLASH_PORT_OK;
}

FlashPortResult_e FlashPort_Verify(uint32_t address, const uint8_t *data, uint32_t length)
{
    const volatile uint8_t *flash = (const volatile uint8_t *)address;
    uint32_t i;

    if ((data == 0) || (length == 0u))
    {
        return FLASH_PORT_ERR_PARAM;
    }
    if (FlashPort_IsAppAddress(address, length) == 0)
    {
        return FLASH_PORT_ERR_RANGE;
    }
    for (i = 0u; i < length; ++i)
    {
        if (flash[i] != data[i])
        {
            return FLASH_PORT_ERR_VERIFY;
        }
    }
    return FLASH_PORT_OK;
}

FlashPortResult_e FlashPort_Crc32(uint32_t address, uint32_t length, uint32_t *out_crc)
{
    Crc32IsoHdlc_t ctx;
    const uint8_t *p;
    uint32_t remaining;

    if ((out_crc == 0) || (length == 0u))
    {
        return FLASH_PORT_ERR_PARAM;
    }
    if (FlashPort_IsAppAddress(address, length) == 0)
    {
        return FLASH_PORT_ERR_RANGE;
    }

    Crc32IsoHdlc_Init(&ctx);
    p = (const uint8_t *)address;
    remaining = length;
    while (remaining > 0u)
    {
        uint32_t chunk = (remaining > 4096u) ? 4096u : remaining;
        Crc32IsoHdlc_Update(&ctx, p, chunk);
        p += chunk;
        remaining -= chunk;
    }
    *out_crc = Crc32IsoHdlc_Final(&ctx);
    return FLASH_PORT_OK;
}
