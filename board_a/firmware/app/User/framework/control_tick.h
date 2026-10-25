#ifndef APP_USER_FRAMEWORK_CONTROL_TICK_H
#define APP_USER_FRAMEWORK_CONTROL_TICK_H

#include <stdint.h>

/* 1 kHz 控制节拍：TIM7 只发点对点通知，真正的周期工作在任务上下文运行（ADR-005）。
 *
 * 分工：
 *   TIM7_IRQHandler -> ControlTick_NotifyFromISR()：记一次节拍时间戳、发通知、让出中断；
 *   ControlTickTask()：醒来后跑一个控制周期，并把诊断计数记下来。
 *
 * 本任务里有一个**控制阶段**：每个周期跑一次由调用方交进来的函数（ControlTickStage_t）。
 * 为什么是函数指针，而不是让 framework 直接调电机/电调服务：framework 不该知道上面有谁
 * （分层），而"本工程这一拍做什么"属于 APP 组合；组合点在 User/app/app_tasks.c，
 * SystemServiceTask 只负责请求放行节拍。
 *
 * 交给控制阶段的 dt_us 是**实测**的（本拍节拍时间戳与上一拍之差）。控制器因此不需要知道
 * 节拍是多少，工程里也不需要任何地方写死"1ms"——把 TIM7 改成 500 Hz，控制器源码一行不动。
 * 通知被合并（漏周期）时只跑最新一拍，dt 自然覆盖整个间隔（ADR-005）。
 *
 * 任务对象由 User/app/app_tasks.c 静态创建：优先级 6，栈 1024 words。 */

/* 控制阶段：本拍节拍时间戳(now_us)与实测周期(dt_us)。在任务上下文运行，必须短且有界。
 * dt_us == 0 表示这是第一拍（还没有上一拍可比），控制阶段应视为"本拍不积分"。 */
typedef void (*ControlTickStage_t)(uint32_t now_us, uint32_t dt_us);

/* 启动责任链的显式 START 边界。可以在任务绑定句柄之前或之后调用，恰好生效一次；
 * ControlTickTask 收到 START 后才启动 TIM7。stage 允许为 0（只跑诊断）；
 * 正式工程必须给，否则"每次释放都执行控制阶段"这条就只是注释。 */
void ControlTick_Start(ControlTickStage_t stage);

/* 诊断计数。全部是 32 位无符号，允许自然回绕；任务上下文写入，
 * tick_notifications 只由 ISR 写入（唯一写者）。 */
typedef struct
{
    uint32_t tick_notifications;         /* ISR 发出的通知累计 */
    uint32_t periods_run;                /* 任务实际执行的周期数 */
    uint32_t missed_periods;             /* 通知被合并而漏掉的周期数 */
    uint32_t read_ok;                    /* SystemLifecycleBB 读取成功次数 */
    uint32_t read_fail;                  /* 读取失败次数（未就绪或两次都撞上发布中） */
    uint32_t guard_retries;              /* 读路径撞上"正在发布"的累计次数（并发直接证据） */
    uint32_t sequence_regressions;       /* 快照序号倒退次数，应恒为 0 */
    uint32_t last_sequence;              /* 最近一次成功读取到的主题序号 */
    uint32_t last_phase;                 /* 最近一次成功读取到的相位 */
    uint32_t last_dt_us;                 /* 实测控制周期（本拍与上一拍节拍时间戳之差） */
    uint32_t max_dt_us;                  /* 实测控制周期最大值；持续大于 2~3ms 就是调度/阻塞问题 */
    uint32_t last_exec_us;               /* 本周期执行时间（含控制阶段） */
    uint32_t max_exec_us;
    uint32_t last_release_latency_us;    /* TIM7 中断 -> 任务开始执行 */
    uint32_t max_release_latency_us;
    uint32_t stack_free_words;           /* 每 1000 拍测一次，避免高频扫描栈 */
} ControlTickDiag_t;

/* 由 TIM7_IRQHandler 调用。只做时间戳与通知，不含任何算法、不解析、不发布 Blackboard。 */
void ControlTick_NotifyFromISR(void);

/* 任务入口由 AppTasks_CreateAll 创建，不返回。 */
void ControlTickTask(void *argument);

/* 只读诊断快照（任务上下文调用）。诊断没有控制权，控制任务也不读它（ADR-012）。 */
void ControlTick_GetDiagnostics(ControlTickDiag_t *out);

#endif /* APP_USER_FRAMEWORK_CONTROL_TICK_H */
