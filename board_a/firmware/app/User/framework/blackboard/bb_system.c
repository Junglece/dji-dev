#include "bb_system.h"

#include "bb_snapshot_core.h"
#include "timebase.h"

#include <string.h>

BB_STATIC_ASSERT_FITS(SystemLifecycleSnapshot_t);

/* 本主题的静态存储：整份快照（16B 元数据 + 载荷），不导出地址。 */
static uint8_t s_snapshot_buffer[sizeof(SystemLifecycleSnapshot_t)];

static BbSlot_t s_lifecycle_slot = BB_SLOT_INIT(s_snapshot_buffer);

/* 公共 sequence 由包装层维护，生产者不填（数据字典 §1.3）。 */
static uint32_t s_publish_sequence;

void SystemLifecycleBB_Init(void)
{
    s_publish_sequence = 0u;
    BbSlot_Reset(&s_lifecycle_slot);
}

void SystemLifecycleBB_Publish(const SystemLifecycleData_t *data, uint32_t valid_mask)
{
    SystemLifecycleSnapshot_t snapshot;

    /* 必须整体置零：XxxSnapshot_t 因 8 字节对齐会在尾部留下填充字节，
     * 不置零就会把栈上未初始化内容一起复制进主题（P4 实测到 `CD 3D 02 08`）。
     * 快照会被整份 memcpy，所以"要复制的字节必须全部已初始化"。 */
    (void)memset(&snapshot, 0, sizeof(snapshot));

    s_publish_sequence += 1u;
    snapshot.meta.publish_timestamp_us = Timebase_NowUs64();
    snapshot.meta.sequence             = s_publish_sequence;
    snapshot.meta.valid_mask           = valid_mask;
    snapshot.data                      = *data;

    BbSlot_Write(&s_lifecycle_slot, &snapshot);
}

bool SystemLifecycleBB_ReadLatest(SystemLifecycleSnapshot_t *snapshot)
{
    return BbSlot_ReadLatest(&s_lifecycle_slot, snapshot);
}

uint32_t SystemLifecycleBB_GetReadRetries(void)
{
    return BbSlot_GetReadRetries(&s_lifecycle_slot);
}
