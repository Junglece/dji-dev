/* APP边界、启动向量和完整镜像CRC检查。 */
#include "app_verify.h"

#include "app_image_layout.h"
#include "flash_port.h"

#define APP_VERIFY_RAM_FIRST   0x20000000u
#define APP_VERIFY_RAM_LAST    0x2001FFE0u   /* 上界=Boot Request 区起点（ADR-004）：栈不得覆盖该保留区 */

/* 初始栈顶须位于普通SRAM内、8字节对齐，且不得越过Boot Request起点。 */
int AppVerify_IsValidMsp(uint32_t stack_pointer)
{
    if (stack_pointer <= APP_VERIFY_RAM_FIRST)   /* 满递减栈：等于 RAM 起点时首次压栈就越界 */
    {
        return 0;
    }
    if (stack_pointer > APP_VERIFY_RAM_LAST)     /* 越过 Boot Request 保留区则拒绝 */
    {
        return 0;
    }
    if ((stack_pointer & 7u) != 0u)              /* AAPCS：公共接口处 SP 需 8 字节对齐 */
    {
        return 0;
    }
    return 1;
}

/* 检查Thumb标志及清标志后的入口地址位于声明镜像内。 */
int AppVerify_IsValidResetHandler(uint32_t reset_handler, uint32_t image_size)
{
    uint32_t address;

    if ((reset_handler & 1u) == 0u)                          /* Cortex-M 复位向量必须置 Thumb 位 */
    {
        return 0;
    }
    if (image_size > APP_IMAGE_MAX_BYTES)                    /* 防御：挡未校验输入造成的越界 */
    {
        return 0;
    }
    address = reset_handler & ~1u;
    if (address < APP_IMAGE_BASE_ADDR)
    {
        return 0;
    }
    if (address >= (APP_IMAGE_BASE_ADDR + image_size))
    {
        return 0;
    }
    return 1;
}

/* 按长度、向量和整镜像CRC顺序复核APP，返回首项错误。 */
AppVerify_Result_e AppVerify_CheckImage(uint32_t image_size, uint32_t expected_crc32, uint32_t *out_actual_crc32)
{
    const volatile uint32_t *vectors = (const volatile uint32_t *)APP_IMAGE_BASE_ADDR;
    uint32_t crc = 0u;

    if ((image_size < APP_IMAGE_MIN_BYTES) ||
        (image_size > APP_IMAGE_MAX_BYTES) ||
        ((image_size & 3u) != 0u))
    {
        return APP_VERIFY_ERR_BOUNDS;
    }
    if (AppVerify_IsValidMsp(vectors[0]) == 0)
    {
        return APP_VERIFY_ERR_MSP;
    }
    if (AppVerify_IsValidResetHandler(vectors[1], image_size) == 0)
    {
        return APP_VERIFY_ERR_RESET_VECTOR;
    }
    if (FlashPort_Crc32(APP_IMAGE_BASE_ADDR, image_size, &crc) != FLASH_PORT_OK)
    {
        return APP_VERIFY_ERR_FLASH_READ;
    }
    if (out_actual_crc32 != 0)
    {
        *out_actual_crc32 = crc;
    }
    if (crc != expected_crc32)
    {
        return APP_VERIFY_ERR_IMAGE_CRC;
    }
    return APP_VERIFY_OK;
}
