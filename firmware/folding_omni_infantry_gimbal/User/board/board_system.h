/* 本板CPU与系统定时硬件接口；无厂商类型，不管理任务或升级决策。 */
#ifndef BOARD_SYSTEM_H
#define BOARD_SYSTEM_H
#include <stdint.h>

/* 板级时钟速查，修改硬件时同时核对本APP的ioc和Core生成配置。
 * HSE=12MHz；PLLM=6、PLLN=168、PLLP=2；HCLK=168MHz。
 * APB1=42MHz，定时器84MHz；APB2=84MHz，定时器168MHz；Flash等待5WS。
 * TIM2：1MHz/32位自由计数，微秒及扩展时间；TIM7：1kHz控制释放。
 * TIM6：1kHz HAL时基；SysTick：1kHz FreeRTOS调度时基，二者不混用。
 * 允许FromISR的NVIC数值为5..15：TIM7=5，CAN RX/IMU DRDY=6，UART/DMA/CAN TX=7。
 * 时钟/频率配置由CubeMX管理；本接口只启动、读取或执行CPU操作。 */

/* 启动已配置的微秒计数器；在CubeMX外设初始化后调用。 */
void BoardSystem_StartMicrosecondCounter(void);
/* 读取原始32位微秒计数，任务或ISR均可调用。 */
uint32_t BoardSystem_ReadMicrosecondCounter(void);
/* 启动1kHz控制中断源，成功返回1。 */
int BoardSystem_StartControlTimer(void);
/* 启动期选择当前镜像的中断向量地址。 */
void BoardSystem_SetVectorTable(uint32_t address);
/* 执行芯片软复位；调用者须先完成升级交接。 */
void BoardSystem_Reset(void);
/* 保存并屏蔽中断，适用于调度器启动前和运行期的极短硬件快照。 */
uint32_t BoardSystem_LockInterrupts(void);
/* 按Lock返回值恢复原中断屏蔽状态，不擅自解除外层屏蔽。 */
void BoardSystem_RestoreInterrupts(uint32_t previous);
#endif
