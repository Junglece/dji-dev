/* TIM2微秒时基及64位软件扩展。 */
#include "system_timebase_1mhz.h"

#include "board_system.h"

/* 低32位同时是上次硬件计数；读改写始终位于同一短临界区。 */
static volatile uint64_t s_time_us;

/* 启动TIM2自由计数并初始化64位扩展状态。 */
void SystemTimebase_Init(void)
{
    BoardSystem_StartMicrosecondCounter();

    s_time_us = SystemTimebase_NowUs();
}

/* 读取32位微秒计数，不改变硬件时基。 */
uint32_t SystemTimebase_NowUs(void)
{
    return BoardSystem_ReadMicrosecondCounter();
}

/* 读取扩展时间后换算为32位毫秒，约49.7天回绕。 */
uint32_t SystemTimebase_NowMs(void)
{
    /* 先扩展再换算，因此低 32 位毫秒约 49.7 天才自然回绕；调用方使用
     * uint32_t 无符号差值即可正确处理该回绕。 */
    return (uint32_t)(SystemTimebase_NowUs64() / 1000u);
}

/* 在短临界区内更新进位并复制一致的64位微秒时间。 */
uint64_t SystemTimebase_NowUs64(void)
{
    uint32_t previous = BoardSystem_LockInterrupts();
    uint32_t now;
    uint64_t result;

    now = SystemTimebase_NowUs();
    /* 无符号差值包含一次32位回绕，不另存高位和上次低位。 */
    s_time_us += (uint32_t)(now - (uint32_t)s_time_us);
    result = s_time_us;
    BoardSystem_RestoreInterrupts(previous);
    return result;
}
