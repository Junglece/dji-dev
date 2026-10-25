/* NOLOAD SRAM中的一次性软件复位升级请求。 */
#include "boot_request.h"
#include "crc32_iso_hdlc.h"

/* 编译期尺寸检查：结构必须恰好 32B */
typedef char boot_request_size_must_be_32[(sizeof(BootRequest_t) == BOOT_REQUEST_BYTES) ? 1 : -1];

/* 链接期放置：scatter 的 RW_BOOTREQ 精确映射到本段（两台镜像同一地址）。
 * 该区必须声明在 load region 之外，否则 __scatterload 会在每次启动时覆盖它。 */
volatile BootRequest_t g_boot_request __attribute__((section(".boot_request"), used));

/* 取得链接器保留的32B软复位交接存储。 */
volatile BootRequest_t *BootRequest_Storage(void)
{
    return &g_boot_request;
}

/* 对请求中参与校验的字段计算CRC32。 */
static uint32_t BootRequest_ComputeCrc(const volatile BootRequest_t *req)
{
    const uint8_t *p = (const uint8_t *)(const void *)req;
    return Crc32IsoHdlc_Compute(p, BOOT_REQUEST_CRC_OFFSET);
}

/* 清空共享请求，防止一次请求被重复消费。 */
void BootRequest_Clear(volatile BootRequest_t *req)
{
    uint8_t *p = (uint8_t *)(void *)req;
    uint32_t i;
    for (i = 0u; i < BOOT_REQUEST_BYTES; ++i)
    {
        p[i] = 0u;
    }
}

/* 填写请求、反码和CRC，供软件复位后的Bootloader消费。 */
void BootRequest_Write(volatile BootRequest_t *req, BootReason_e reason)
{
    uint32_t next_sequence = 1u;

    if (req->magic == BOOT_REQUEST_MAGIC)
    {
        next_sequence = req->sequence + 1u;   /* 保留序号连续性 */
    }
    BootRequest_Clear(req);
    req->magic          = BOOT_REQUEST_MAGIC;
    req->magic_inv      = BOOT_REQUEST_MAGIC_INV;
    req->struct_version = (uint16_t)BOOT_REQUEST_VERSION;
    req->struct_size    = (uint16_t)BOOT_REQUEST_BYTES;
    req->reason         = (uint32_t)reason;
    req->sequence       = next_sequence;
    req->reserved       = 0u;
    req->crc32          = BootRequest_ComputeCrc(req);
    req->crc32_inv      = ~req->crc32;
}

/* 验证请求标记、反码、原因和CRC，非法时返回无请求。 */
int BootRequest_Validate(const volatile BootRequest_t *req)
{
    if (req->magic != BOOT_REQUEST_MAGIC)                        { return 0; }
    if (req->magic_inv != BOOT_REQUEST_MAGIC_INV)                { return 0; }
    if (req->struct_version != (uint16_t)BOOT_REQUEST_VERSION)   { return 0; }
    if (req->struct_size != (uint16_t)BOOT_REQUEST_BYTES)        { return 0; }
    if (req->reason > (uint32_t)BOOT_REASON_APP_INVALID)         { return 0; }
    if (req->reserved != 0u)                                     { return 0; }
    if (req->crc32_inv != ~req->crc32)                           { return 0; }
    if (BootRequest_ComputeCrc(req) != req->crc32)               { return 0; }
    return 1;
}

/* 复制并校验请求，随后清除存储，返回有效进入原因。 */
BootReason_e BootRequest_Consume(volatile BootRequest_t *req)
{
    BootReason_e reason = BOOT_REASON_NONE;

    if (BootRequest_Validate(req) != 0)
    {
        reason = (BootReason_e)req->reason;
    }
    BootRequest_Clear(req);   /* 无论有效与否都清除：半写/残留不得重复触发 */
    return reason;
}

