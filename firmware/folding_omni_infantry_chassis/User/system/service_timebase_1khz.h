/* TIM7通知、实测dt与时序诊断；不含APP业务。 */
#ifndef SERVICE_TIMEBASE_1KHZ_H
#define SERVICE_TIMEBASE_1KHZ_H
#include <stdint.h>

/* TIM7释放控制任务，TIM2测量真实时间；本模块没有任务循环或业务回调。 */
typedef struct
{
    uint32_t tick_notifications;
    uint32_t periods_run;
    uint32_t missed_periods;
    uint32_t last_dt_us;
    uint32_t max_dt_us;
    uint32_t last_exec_us;
    uint32_t max_exec_us;
    uint32_t last_release_latency_us;
    uint32_t max_release_latency_us;
    uint32_t stack_free_words;
    uint32_t start_failures; /* TIM7启动失败次数；不改变已有状态协议布局。 */
} ServiceTimebase1kHzDiag_t;

/* 唯一控制任务进入时绑定自己的句柄并启动TIM7，成功返回1。 */
int ServiceTimebase1kHz_Start(void);
/* TIM7 ISR入口，只记时间和通知。 */
void ServiceTimebase1kHz_NotifyFromISR(void);
/* 控制任务阻塞等节拍；首拍dt=0，合并通知不补跑旧拍。 */
void ServiceTimebase1kHz_Wait(uint32_t *now_us, uint32_t *dt_us);
/* 本拍控制与遥测提交完成后记录耗时，不扫描栈。 */
void ServiceTimebase1kHz_EndPeriod(uint32_t started_us);
/* 仅任务上下文：复制诊断并按需统计控制任务栈；尚未绑定时栈字段为0。 */
void ServiceTimebase1kHz_GetDiagnostics(ServiceTimebase1kHzDiag_t *out);

#endif
