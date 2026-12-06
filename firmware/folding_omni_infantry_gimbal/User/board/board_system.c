/* 本板TIM2/TIM7和Cortex CPU操作；移植时只替换此硬件实现。 */
#include "board_system.h"
#include "tim.h"
#include "stm32f4xx_hal.h"

/* TIM2已由CubeMX配置为1MHz自由计数，不开启计数中断。 */
void BoardSystem_StartMicrosecondCounter(void)
{
    (void)HAL_TIM_Base_Start(&htim2);
}

/* 单次32位寄存器读取，不扩展时间或解释业务。 */
uint32_t BoardSystem_ReadMicrosecondCounter(void)
{
    return (uint32_t)__HAL_TIM_GET_COUNTER(&htim2);
}

/* TIM7只释放控制任务，不在此计算或创建任务。 */
int BoardSystem_StartControlTimer(void)
{
    return HAL_TIM_Base_Start_IT(&htim7) == HAL_OK;
}

/* 向量地址由当前镜像给出，Board只执行硬件写入。 */
void BoardSystem_SetVectorTable(uint32_t address)
{
    SCB->VTOR = address;
}

/* 上层完成安全态和Boot Request后调用，不自行决定重启。 */
void BoardSystem_Reset(void)
{
    NVIC_SystemReset();
}

/* 不依赖FreeRTOS临界区嵌套计数，可在调度器启动前使用。 */
uint32_t BoardSystem_LockInterrupts(void)
{
    uint32_t previous = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return previous;
}

/* 保留进入前的屏蔽状态，与Lock配对。 */
void BoardSystem_RestoreInterrupts(uint32_t previous)
{
    __DMB();
    if ((previous & 1u) == 0u) __enable_irq();
}
