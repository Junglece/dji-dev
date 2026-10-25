#ifndef APP_USER_SERVICE_SYSTEM_SERVICE_H
#define APP_USER_SERVICE_SYSTEM_SERVICE_H

#include <stdint.h>   /* 台架脉冲接口用 uint32_t；本头不再"靠别人先包含 stdint.h" */

/* System Service：低频系统工作（LED 心跳、按键扫描、主机链路轮询）的唯一承载者，
 * 并且是"当前是否允许执行器输出"的唯一裁决者。
 *
 * 存在的理由（ADR-012）：本工程不建立集中 Fault Manager，故障由业务模块局部
 * 回退；那么"允不允许输出"就必须只有一个计算处，否则每个模块都会长出自己的一套
 * 许可判断。
 *
 * 任务归属：任务对象、栈（512 words = 2048B）与优先级由 User/app/app_tasks.c 静态创建
 * （main 的 USER CODE 2 在调度器启动前调用 AppTasks_CreateAll）。CubeMX 生成的
 * freertos.c 只保留 Spare 占位，不持有任何业务任务。
 *
 * 相位与放行：P4 已由本模块发布 SystemLifecycleBB，并通过显式START放行ControlTick；
 * P6 接入真实执行器后，仍只从这里取得统一的输出许可。 */

/* 任务入口，函数体在本模块，不返回。由 AppTasks_CreateAll 创建。 */
void SystemServiceTask(void *argument);

/* control_output_allowed 的唯一计算处。
 * P4 没有任何业务任务与执行器，所以当前生命周期停在STARTING、答案恒为"禁止"；
 * P6 只有在启动条件明确满足后才能推进到ACTIVE。 */
int SystemService_OutputAllowed(void);

/* ---- 台架输出脉冲（P6a，2026-09-24 甲方同意）----
 * 语义：**一次设定换来一个短窗口**。每个脉冲只允许窗口内的非零输出，过期自动失效。
 * 为什么需要它：OutputAllowed() 是"允不允许执行器输出"的唯一计算处（ADR-012）。
 * 台架要转电机，就必须让这道门在某个条件下放行；若不设这个条件、直接在台架路径上绕过它，
 * 就等于固件里存在一条"随时能给非零输出"的旁路——今天方便，将来是隐患。
 * 它挡的具体事故：PC 崩了 / 网线掉了 / 人切走了窗口，而最后一次电流还留在固件里。
 * 边界：只在 STARTING 相位下生效（ACTIVE 本来就允许），且窗口长度是常数，不接受任意值。 */
void     SystemService_GrantOutputPulse(uint32_t until_ms);
void     SystemService_RevokeOutputPulse(void);
uint32_t SystemService_GetOutputPulseUntilMs(void);

#endif /* APP_USER_SERVICE_SYSTEM_SERVICE_H */
