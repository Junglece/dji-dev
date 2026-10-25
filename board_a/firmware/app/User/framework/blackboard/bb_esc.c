#include "bb_esc.h"

#include <string.h>

#include "bb_snapshot_core.h"
#include "timebase.h"

BB_STATIC_ASSERT_FITS(EscStateSnapshot_t);

static uint8_t s_snapshot_buffer[sizeof(EscStateSnapshot_t)];

static BbSlot_t s_esc_slot = BB_SLOT_INIT(s_snapshot_buffer);

static uint32_t s_publish_sequence;

void EscStateBB_Init(void)
{
    s_publish_sequence = 0u;
    BbSlot_Reset(&s_esc_slot);
}

void EscStateBB_Publish(const EscStatusSnapshot_t *data)
{
    EscStateSnapshot_t snapshot;

    /* 整体置零：快照尾部的对齐填充也必须在复制范围内已初始化。 */
    (void)memset(&snapshot, 0, sizeof(snapshot));

    s_publish_sequence += 1u;
    snapshot.meta.publish_timestamp_us = Timebase_NowUs64();
    snapshot.meta.sequence             = s_publish_sequence;
    snapshot.meta.valid_mask           = 1u;
    snapshot.data                      = *data;

    BbSlot_Write(&s_esc_slot, &snapshot);
}

bool EscStateBB_ReadLatest(EscStateSnapshot_t *snapshot)
{
    return BbSlot_ReadLatest(&s_esc_slot, snapshot);
}

uint32_t EscStateBB_GetReadRetries(void)
{
    return BbSlot_GetReadRetries(&s_esc_slot);
}
