/* NOLOAD SRAM中的一次性软件复位升级请求。 */
#ifndef SHARED_BOOT_CONTRACT_BOOT_REQUEST_H
#define SHARED_BOOT_CONTRACT_BOOT_REQUEST_H

#include <stdint.h>

/* Boot Request：APP 与 Bootloader 的软复位交接区（ADR-004）
 * 地址：0x2001FFE0..0x2001FFFF（32B，NOLOAD/UNINIT）
 * 语义：APP 写入 -> 复位 -> Bootloader 读取并立即清除；不承诺掉电保持
 */

#define BOOT_REQUEST_BASE_ADDR   0x2001FFE0u
#define BOOT_REQUEST_BYTES       32u
#define BOOT_REQUEST_CRC_OFFSET  24u            /* CRC 覆盖 [0,24) */
#define BOOT_REQUEST_MAGIC       0x544F4F42u    /* 'B','O','O','T' */
#define BOOT_REQUEST_MAGIC_INV   0xABB0B0BDu    /* ~magic */
#define BOOT_REQUEST_VERSION     1u

typedef enum
{
    BOOT_REASON_NONE            = 0u,   /* 无有效请求（正常上电/已消费） */
    BOOT_REASON_APP_REQUEST     = 1u,   /* APP 软请求进入升级 */
    BOOT_REASON_BUTTON_FORCE    = 2u,   /* 上电长按强制进入 */
    BOOT_REASON_APP_INVALID     = 3u    /* APP 校验失败（BL 判定） */
} BootReason_e;

/* 数值 4 保留，不复用。 */

typedef struct
{
    uint32_t magic;           /* +0  */
    uint32_t magic_inv;       /* +4  */
    uint16_t struct_version;  /* +8  */
    uint16_t struct_size;     /* +10 */
    uint32_t reason;          /* +12 */
    uint32_t sequence;        /* +16 */
    uint32_t reserved;        /* +20 */
    uint32_t crc32;           /* +24 */
    uint32_t crc32_inv;       /* +28 */
} BootRequest_t;

/* 共享区访问点：两块镜像都只通过它取地址（实现可换，调用方不变） */
volatile BootRequest_t *BootRequest_Storage(void);

void         BootRequest_Clear(volatile BootRequest_t *req);
void         BootRequest_Write(volatile BootRequest_t *req, BootReason_e reason);  /* APP 写入软请求并复位 */
int          BootRequest_Validate(const volatile BootRequest_t *req);
BootReason_e BootRequest_Consume(volatile BootRequest_t *req);   /* 校验 -> 取值 -> 立即清除 */

#endif /* SHARED_BOOT_CONTRACT_BOOT_REQUEST_H */
