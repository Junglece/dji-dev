#include "bb_imu.h"

#include <string.h>

#include "bb_snapshot_core.h"
#include "timebase.h"

#include "FreeRTOS.h"
#include "task.h"

BB_STATIC_ASSERT_FITS(ImuSampleSnapshot_t);

static uint8_t s_snapshot_buffer[sizeof(ImuSampleSnapshot_t)];

static BbSlot_t s_gyro_slot = BB_SLOT_INIT(s_snapshot_buffer);

static uint32_t s_publish_sequence;

static void *s_notify_task;   /* 有发布就通知它一次（任务上下文），见头文件说明 */

void ImuSampleBB_Init(void)
{
    s_publish_sequence = 0u;
    BbSlot_Reset(&s_gyro_slot);
}

void ImuSampleBB_Publish(const ImuSampleData_t *data, uint32_t valid_mask)
{
    ImuSampleSnapshot_t snapshot;

    /* 整体置零：快照尾部对齐填充也必须在复制范围内已初始化（P4 教训）。 */
    (void)memset(&snapshot, 0, sizeof(snapshot));

    s_publish_sequence += 1u;
    snapshot.meta.publish_timestamp_us = Timebase_NowUs64();
    snapshot.meta.sequence             = s_publish_sequence;
    snapshot.meta.valid_mask           = valid_mask;
    snapshot.data                      = *data;

    BbSlot_Write(&s_gyro_slot, &snapshot);

    if (s_notify_task != 0)
    {
        (void)xTaskNotifyGive((TaskHandle_t)s_notify_task);
    }
}

void ImuSampleBB_SetNotifyTask(void *task)
{
    s_notify_task = task;
}

bool ImuSampleBB_ReadLatest(ImuSampleSnapshot_t *snapshot)
{
    return BbSlot_ReadLatest(&s_gyro_slot, snapshot);
}

uint32_t ImuSampleBB_GetReadRetries(void)
{
    return BbSlot_GetReadRetries(&s_gyro_slot);
}
