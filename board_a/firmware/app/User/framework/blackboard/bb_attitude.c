#include "bb_attitude.h"

#include <string.h>

#include "bb_snapshot_core.h"
#include "timebase.h"

BB_STATIC_ASSERT_FITS(AttitudeSnapshot_t);

static uint8_t s_snapshot_buffer[sizeof(AttitudeSnapshot_t)];

static BbSlot_t s_attitude_slot = BB_SLOT_INIT(s_snapshot_buffer);

static uint32_t s_publish_sequence;

void AttitudeBB_Init(void)
{
    s_publish_sequence = 0u;
    BbSlot_Reset(&s_attitude_slot);
}

void AttitudeBB_Publish(const AttitudeData_t *data, uint32_t valid_mask)
{
    AttitudeSnapshot_t snapshot;

    (void)memset(&snapshot, 0, sizeof(snapshot));

    s_publish_sequence += 1u;
    snapshot.meta.publish_timestamp_us = Timebase_NowUs64();
    snapshot.meta.sequence             = s_publish_sequence;
    snapshot.meta.valid_mask           = valid_mask;
    snapshot.data                      = *data;

    BbSlot_Write(&s_attitude_slot, &snapshot);
}

bool AttitudeBB_ReadLatest(AttitudeSnapshot_t *snapshot)
{
    return BbSlot_ReadLatest(&s_attitude_slot, snapshot);
}

uint32_t AttitudeBB_GetReadRetries(void)
{
    return BbSlot_GetReadRetries(&s_attitude_slot);
}
