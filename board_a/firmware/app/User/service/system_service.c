#include "system_service.h"

#include "app/app_tasks.h"
#include "app_boot.h"
#include "app_led.h"
#include "bb_system.h"
#include "button.h"
#include "timebase.h"

#include "FreeRTOS.h"
#include "task.h"

/* 任务周期 10ms。取它的两个理由：
 *   LED  ：启动灯型最小步进 100ms、心跳 250ms 翻转，10ms 绰绰有余；
 *   按键 ：消抖基线 30ms，10ms 采样是它的 1/3，不会跨过整个抖动窗口。
 * 上位机链路曾经也挂在这个周期上（每轮最多处理一帧），P5.2a 起改由数据到达
 * 驱动的接收任务处理，本任务不再参与串口时序。
 * 当前预算窗口为每 10ms 不超过 300us，后续按实测调整。 */
#define SYSTEM_SERVICE_PERIOD_MS  10u

/* 相位是本任务的私有状态，对外只有两个出口：SystemLifecycleBB 快照与
 * SystemService_OutputAllowed()。P4 里没有任何东西会把相位推过 STARTING，
 * 这正是本阶段要求的"执行器输出默认禁止"。 */
static SystemPhase_e s_lifecycle_phase = SYSTEM_PHASE_STARTING;

/* 台架输出脉冲的截止时刻（0 = 没有授权）。由 0x50 op=1 授予、op=2 撤销、过期自然失效。 */
static volatile uint32_t s_output_pulse_until_ms;

static void SystemService_PublishLifecycle(void)
{
    SystemLifecycleData_t data;

    data.phase                  = s_lifecycle_phase;
    data.control_output_allowed = (uint8_t)SystemService_OutputAllowed();
    data.reserved[0]            = 0u;
    data.reserved[1]            = 0u;

    /* 每周期重发：快照带发布时间，消费者据此判断年龄。只在变化时发会让时间戳长期
     * 停在过去，反而分不清"状态没变"和"生产者已经停了"。 */
    SystemLifecycleBB_Publish(&data, (uint32_t)SYSTEM_LIFECYCLE_VALID_BASIC);
}

void SystemServiceTask(void *argument)
{
    TickType_t last_wake;

    (void)argument;

    /* 任务都由 AppTasks_CreateAll 创建好了，这里只做本模块的运行期初始化。
     * AppLed_Init() 把灯置到启动灯型的第一步；Button_Init() 要把当前电平
     * 当成"从此刻起观察"的起点。串口/CAN/IMU 的武装在各任务入口，不在这里。 */
    AppLed_Init();
    Button_Init(Timebase_NowMs());

    SystemService_PublishLifecycle();   /* 先发一份，让主题在第一个周期就可读 */
    AppTasks_StartControlTick();        /* 控制任务随后启动 TIM7；输出许可仍由本模块裁决 */

    last_wake = xTaskGetTickCount();

    for (;;)
    {
        uint32_t      now;
        ButtonEvent_e event;

        Timebase_Extend();   /* 维护 64 位时间轴的高 32 位（每 10ms 一次） */
        now = Timebase_NowMs();   /* 全工程唯一毫秒时间来源，约49.7天自然回绕 */
        event = Button_Scan(now);

        AppLed_Tick(now);    /* 启动灯型 -> 2Hz 心跳 */

        /* 按键只产生语义事件，解释放在消费方：P4 只把长按解释成"进入 Bootloader"。
         * BUTTON_EVENT_SHORT 当前没有消费者；有明确交互需求时再接入。 */
        if (event == BUTTON_EVENT_LONG)
        {
            AppBoot_RequestUpgrade();   /* 置安全态 -> 写 Boot Request -> 复位，不返回 */
        }

        SystemService_PublishLifecycle();

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SYSTEM_SERVICE_PERIOD_MS));
    }
}

int SystemService_OutputAllowed(void)
{
    uint32_t now;

    if (s_lifecycle_phase == SYSTEM_PHASE_ACTIVE)
    {
        return 1;
    }

    /* 台架脉冲：显式、短时、可审计的例外（见 system_service.h 的说明）。 */
    now = Timebase_NowMs();
    /* 截止值 0 表示"没有授权"，不是"已到期"：没有这个非零判断，运行到 uint32
     * 毫秒计数后半段时 0 会被误判成"尚未到期"。 */
    return ((s_output_pulse_until_ms != 0u) &&
            ((int32_t)(now - s_output_pulse_until_ms) < 0)) ? 1 : 0;
}

void SystemService_GrantOutputPulse(uint32_t until_ms)
{
    s_output_pulse_until_ms = until_ms;
}

void SystemService_RevokeOutputPulse(void)
{
    s_output_pulse_until_ms = 0u;
}

uint32_t SystemService_GetOutputPulseUntilMs(void)
{
    return s_output_pulse_until_ms;
}
