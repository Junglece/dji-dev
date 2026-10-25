#include "esc_service.h"

#include <string.h>

#include "bb_esc.h"
#include "bb_system.h"
#include "can_service.h"
#include "config_service.h"
#include "esc_codec.h"
#include "esc_pwm_out.h"
#include "timebase.h"
#include "tuning_messages.h"

#include "FreeRTOS.h"
#include "task.h"

/* 状态由本模块独占：目标/实际/计数/online/相位，1 kHz 更新一次。 */
static EscStatusSnapshot_t s_state;

/* 两条命令帧各自的新鲜度：
 *   [0] = 0x130（ch1..4）、[1] = 0x131（ch5..8）。
 * 任意一条在 esc_timeout_ms 内没有更新 -> 全机停车（用户 2026-10-03 定的模型）。 */
static uint32_t s_last_rx_us[2];
static uint8_t  s_rx_seen[2];
static uint8_t  s_all_stop;    /* 已经因超时全停（避免重复计数） */

static uint16_t EscService_ZeroUs(void)
{
    return (uint16_t)ConfigService_GetU32(PROTO_PARAM_ESC_PULSE_ZERO_US);
}

static uint16_t EscService_MinUs(void)
{
    return (uint16_t)ConfigService_GetU32(PROTO_PARAM_ESC_PULSE_MIN_US);
}

static uint16_t EscService_MaxUs(void)
{
    return (uint16_t)ConfigService_GetU32(PROTO_PARAM_ESC_PULSE_MAX_US);
}

void EscService_Init(void)
{
    uint16_t zero = EscService_ZeroUs();
    uint8_t  index;

    (void)memset(&s_state, 0, sizeof(s_state));
    for (index = 0u; index < PROTO_ESC_CHANNELS; ++index)
    {
        s_state.target_us[index] = zero;
        s_state.actual_us[index] = zero;
    }
    s_last_rx_us[0] = 0u;
    s_last_rx_us[1] = 0u;
    s_rx_seen[0]    = 0u;
    s_rx_seen[1]    = 0u;
    s_all_stop      = 1u;   /* 还没收到任何命令 = 处于全停，首次不记超时事件 */

    EscStateBB_Publish(&s_state);   /* 先发一份，让主题在第一个周期就可读 */
}

void EscService_OnCanFrame(const CanRawFrame_t *frame)
{
    uint16_t pulses[PROTO_ESC_PER_FRAME];
    uint16_t min_us;
    uint16_t max_us;
    uint8_t  base;
    uint8_t  group;
    uint8_t  index;

    if (frame == 0)
    {
        return;
    }
    if (frame->std_id == PROTO_ESC_CMD_ID_LOW)
    {
        base  = 0u;
        group = 0u;
    }
    else if (frame->std_id == PROTO_ESC_CMD_ID_HIGH)
    {
        base  = PROTO_ESC_PER_FRAME;
        group = 1u;
    }
    else
    {
        return;
    }

    if (EscCodec_DecodeCommand(frame->data, frame->dlc, pulses) == 0)
    {
        s_state.frames_rejected += 1u;   /* DLC 不是 8：整帧拒绝，目标值不变 */
        return;
    }

    min_us = EscService_MinUs();
    max_us = EscService_MaxUs();

    /* 4 路必须一次性提交：控制拍（更高优先级）可能随时来取目标值，
     * 分几次写会让它读到"一半新一半旧"的油门组合。 */
    taskENTER_CRITICAL();
    for (index = 0u; index < PROTO_ESC_PER_FRAME; ++index)
    {
        if (EscCodec_ClampPulse(&pulses[index], min_us, max_us) != 0)
        {
            s_state.clamp_count += 1u;   /* 单路越界只钳自己，不影响其它通道 */
        }
        s_state.target_us[base + index] = pulses[index];
    }
    s_state.frames_ok            += 1u;
    s_state.last_rx_timestamp_us  = frame->rx_timestamp_us;
    s_last_rx_us[group]           = frame->rx_timestamp_us;
    s_rx_seen[group]              = 1u;
    taskEXIT_CRITICAL();   /* online 由 Step 按两条帧的新鲜度统一判定 */
}

void EscService_BenchSetAll(const EscBenchCommand_t *command)
{
    uint16_t min_us;
    uint16_t max_us;
    uint8_t  index;

    if (command == 0)
    {
        return;
    }
    min_us = EscService_MinUs();
    max_us = EscService_MaxUs();

    taskENTER_CRITICAL();
    for (index = 0u; index < PROTO_ESC_CHANNELS; ++index)
    {
        uint16_t pulse = command->pulse_us[index];

        if (EscCodec_ClampPulse(&pulse, min_us, max_us) != 0)
        {
            s_state.clamp_count += 1u;
        }
        s_state.target_us[index] = pulse;
    }
    taskEXIT_CRITICAL();
}

void EscService_Step(uint32_t now_us)
{
    uint32_t timeout_us = ConfigService_GetU32(PROTO_PARAM_ESC_TIMEOUT_MS) * 1000u;
    uint16_t zero = EscService_ZeroUs();
    uint16_t targets[PROTO_ESC_CHANNELS];
    uint8_t  stale;
    uint8_t  index;

    /* 1) 新鲜度判定：两条命令帧都必须"活着"。
     *    任意一条从未收到，或超过 esc_timeout_ms 没更新 -> stale = 1 -> 全机停车。 */
    taskENTER_CRITICAL();
    stale = ((s_rx_seen[0] == 0u) || (s_rx_seen[1] == 0u)) ? 1u : 0u;
    if ((stale == 0u) &&
        ((Timebase_ElapsedUs(s_last_rx_us[0], now_us) > timeout_us) ||
         (Timebase_ElapsedUs(s_last_rx_us[1], now_us) > timeout_us)))
    {
        stale = 1u;
    }

    if (stale != 0u)
    {
        if (s_all_stop == 0u)
        {
            s_all_stop = 1u;
            s_state.timeout_events += 1u;   /* 只在"在线 -> 全停"那一次计数 */
        }
        s_state.online = 0u;
        for (index = 0u; index < PROTO_ESC_CHANNELS; ++index)
        {
            s_state.target_us[index] = zero;   /* 全机停车：目标一起回零油门 */
        }
    }
    else
    {
        s_all_stop     = 0u;
        s_state.online = 1u;
    }

    /* 8 路目标一次取齐：写者（CAN 解析任务 / 串口台架命令）可能被本任务打断。 */
    for (index = 0u; index < PROTO_ESC_CHANNELS; ++index)
    {
        targets[index] = (stale != 0u) ? zero : s_state.target_us[index];
    }
    taskEXIT_CRITICAL();

    /* 2) 落 CCR 并读回实际值；回传帧发的就是读回值。
     *    注意：这条执行器路径的输出许可 = 上面两条命令帧的新鲜度，
     *    不再走 SystemService_OutputAllowed()（用户 2026-10-03 定的安全模型）。 */
    for (index = 0u; index < PROTO_ESC_CHANNELS; ++index)
    {
        EscPwmOut_SetPulseUs(index, targets[index]);
        s_state.actual_us[index] = EscPwmOut_GetPulseUs(index);
    }

    /* 4) 相位是观测字段：读生命周期快照，读不到就保持上次值。 */
    {
        SystemLifecycleSnapshot_t lifecycle;

        if (SystemLifecycleBB_ReadLatest(&lifecycle))
        {
            s_state.phase = (uint8_t)lifecycle.data.phase;
        }
    }

    EscStateBB_Publish(&s_state);

    /* 5) 回传：每 1 ms 两帧（0x132 ch1..4、0x133 ch5..8），i16 = 实际脉宽 − 1500。 */
    {
        uint8_t feedback[PROTO_ESC_FB_FRAME_BYTES];

        (void)memset(feedback, 0, sizeof(feedback));
        EscCodec_EncodeFeedback(&s_state.actual_us[0], feedback);
        CanService_SubmitCan1Frame(PROTO_ESC_FB_ID_LOW, feedback, PROTO_ESC_FB_FRAME_BYTES);

        (void)memset(feedback, 0, sizeof(feedback));
        EscCodec_EncodeFeedback(&s_state.actual_us[PROTO_ESC_PER_FRAME], feedback);
        CanService_SubmitCan1Frame(PROTO_ESC_FB_ID_HIGH, feedback, PROTO_ESC_FB_FRAME_BYTES);
    }
}
