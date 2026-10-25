#include "bb_snapshot_core.h"

#include "bb_attitude.h"
#include "bb_config.h"
#include "bb_esc.h"
#include "bb_imu.h"
#include "bb_system.h"

#include <string.h>

#include "stm32f4xx.h"   /* 只为 CMSIS 的 __DMB() 内存屏障 */

/* 一致性机制（数据字典 §1.1）：
 *   写：guard 变奇数 -> 复制完整载荷 -> 内存屏障 -> guard 变偶数
 *   读：读 guard（须为偶数）-> 复制 -> 屏障 -> 复读 guard，两次相同且仍为偶数才算成功
 *   读取最多尝试 BB_READ_ATTEMPTS 次，不自旋等待；失败时保持调用方对象不变。
 * 只有唯一生产者可写；正式主题不在 ISR 发布。 */
#define BB_READ_ATTEMPTS 2u

void Blackboard_InitAll(void)
{
    /* 显式组合点：每个领域一行，不宏生成、不自动注册。
     * 新增主题必须在这里出现，否则"忘了初始化"会表现为永远读不到（首次读取明确失败）。 */
    SystemLifecycleBB_Init();
    ConfigBB_Init();
    ImuSampleBB_Init();
    AttitudeBB_Init();
    EscStateBB_Init();
}

void BbSlot_Reset(BbSlot_t *slot)
{
    slot->guard       = 0u;
    slot->initialized = 0u;
    slot->read_retries = 0u;
}

void BbSlot_Write(BbSlot_t *slot, const void *data)
{
    slot->guard += 1u;                      /* 奇数：消费者必须放弃本次读取 */
    __DMB();
    (void)memcpy(slot->storage, data, slot->length);
    __DMB();
    slot->initialized = 1u;                 /* 先置有效，再把 guard 放回偶数 */
    slot->guard += 1u;
}

bool BbSlot_ReadLatest(BbSlot_t *slot, void *out)
{
    uint8_t  staging[BB_MAX_SNAPSHOT_BYTES];
    uint32_t attempt;

    /* 正常主题还必须在主题包装层通过BB_STATIC_ASSERT_FITS；这里保留运行期防线，
     * 即使未来包装层漏写检查，也只能明确失败，不能覆盖任务栈。 */
    if ((slot == 0) || (out == 0) || (slot->length > BB_MAX_SNAPSHOT_BYTES))
    {
        return false;
    }

    for (attempt = 0u; attempt < BB_READ_ATTEMPTS; ++attempt)
    {
        uint32_t before;

        /* 从未成功发布过：这是"未就绪"，不是相撞，不计入 read_retries，
         * 也不要把任何字节写进调用方对象。 */
        if (slot->initialized == 0u)
        {
            return false;
        }
        before = slot->guard;
        if ((before & 1u) != 0u)
        {
            slot->read_retries += 1u;       /* 正在发布：只计数，不自旋 */
            continue;
        }

        /* 先复制到本地暂存：只有确认整份有效才落到调用方对象，
         * 这样"读取失败时调用方对象保持原样"（数据字典 §1.4）才能真正成立。 */
        __DMB();
        (void)memcpy(staging, slot->storage, slot->length);
        __DMB();
        if (slot->guard == before)
        {
            (void)memcpy(out, staging, slot->length);
            return true;
        }
        slot->read_retries += 1u;           /* 复制期间 guard 变了：整份作废 */
    }
    return false;
}

uint32_t BbSlot_GetReadRetries(const BbSlot_t *slot)
{
    return slot->read_retries;
}
