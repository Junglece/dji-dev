#include "bb_config.h"

#include <string.h>

#include "bb_snapshot_core.h"
#include "timebase.h"

BB_STATIC_ASSERT_FITS(ConfigSnapshot_t);

static uint8_t s_snapshot_buffer[sizeof(ConfigSnapshot_t)];

static BbSlot_t s_config_slot = BB_SLOT_INIT(s_snapshot_buffer);

static uint32_t s_publish_sequence;

void ConfigBB_Init(void)
{
    s_publish_sequence = 0u;
    BbSlot_Reset(&s_config_slot);
}

void ConfigBB_Publish(const ConfigData_t *data)
{
    ConfigSnapshot_t snapshot;

    /* 整体置零：快照尾部的 8 字节对齐填充也必须在复制范围内已初始化（P4 教训）。 */
    (void)memset(&snapshot, 0, sizeof(snapshot));

    s_publish_sequence += 1u;
    snapshot.meta.publish_timestamp_us = Timebase_NowUs64();
    snapshot.meta.sequence             = s_publish_sequence;
    snapshot.meta.valid_mask           = 1u;
    snapshot.data                      = *data;

    BbSlot_Write(&s_config_slot, &snapshot);
}

bool ConfigBB_ReadLatest(ConfigSnapshot_t *snapshot)
{
    return BbSlot_ReadLatest(&s_config_slot, snapshot);
}

uint32_t ConfigBB_GetReadRetries(void)
{
    return BbSlot_GetReadRetries(&s_config_slot);
}
