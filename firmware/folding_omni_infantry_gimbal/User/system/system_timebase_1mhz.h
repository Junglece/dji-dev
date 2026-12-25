/* 系统微秒时间与64位扩展；具体计数器由Board提供。 */
#ifndef SYSTEM_TIMEBASE_1MHZ_H
#define SYSTEM_TIMEBASE_1MHZ_H

#include <stdint.h>

/* Board提供1MHz/32位自由计数，约71.6分钟回绕。间隔用无符号差值计算。
 * 本模块维护系统时间语义，不操作具体定时器；厂商库内部超时不改用本接口。 */

/* 启动本板已配置的微秒计数器，在外设配置完成后调用一次。 */
void SystemTimebase_Init(void);

/* 当前计数值，单位微秒。回绕后数值自然变小，不要当绝对时间用。 */
uint32_t SystemTimebase_NowUs(void);

/* 由64位时间轴派生的低32位毫秒计数，约49.7天自然回绕。
 * 毫秒间隔继续使用uint32_t无符号减法。 */
uint32_t SystemTimebase_NowMs(void);

/* 以Board短临界区维护单一64位时间值，低32位同时是上次硬件读数。
 * NowUs64或NowMs的调用间隔须小于71.6分钟；当前系统任务每10ms读取NowMs。 */
uint64_t SystemTimebase_NowUs64(void);

/* 每拍检查同一来源。过期后须换帧，避免微秒计数器整圈回绕时旧值复活。 */
typedef struct
{
    uint32_t sample;
    uint8_t expired;
} SampleAge_t;

static inline int SampleAge_IsFresh(SampleAge_t *last, uint32_t sample, uint32_t age_us, uint32_t timeout_us)
{
    if (sample != last->sample) last->expired = 0u;
    last->sample = sample;
    if (age_us >= timeout_us) last->expired = 1u;
    return !last->expired;
}

#endif /* SYSTEM_TIMEBASE_1MHZ_H */
