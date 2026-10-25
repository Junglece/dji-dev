#include "motor_service.h"

#include <string.h>

#include "can_service.h"
#include "system_service.h"
#include "timebase.h"

#include "FreeRTOS.h"
#include "task.h"

typedef struct
{
    DjiMotorFeedbackRaw_t raw;
    uint32_t              frames;
    uint32_t              last_ts_us;
    uint16_t              std_id;
    uint8_t               seen;
    uint8_t               reserved;
} MotorServiceEntry_t;

static MotorServiceEntry_t s_motors[MOTOR_SERVICE_MAX_MOTORS];

/* ---- 台架输出状态（只有 CAN TX 任务与主机命令会碰） ---- */
static int16_t  s_bench_current;          /* 已钳位的命令值 */
static uint8_t  s_bench_motor_id;
static uint32_t s_bench_pulse_until_ms;   /* 命令有效期 */
static uint32_t s_bench_tick_until_ms;    /* 帧发送窗口（= 命令有效期 + 零帧保持段） */
static uint32_t s_bench_frames_sent;
static uint32_t s_bench_overrun_stops;
static uint32_t s_bench_clamp_count;
static uint8_t  s_bench_overrun_flag;
static uint8_t  s_bench_tick_active;

/* 速度环状态（L4）：只在 CAN TX 任务的 1kHz tick 与主机命令里改。 */
static uint8_t  s_speed_loop;
static int16_t  s_speed_setpoint;
static int16_t  s_speed_measured;
static float    s_speed_integral;
static uint32_t s_speed_updates;
static uint8_t  s_speed_saturated;

/* 多圈角度累积（转子计数）与位置环状态。 */
static int32_t  s_position_counts;
static uint16_t s_position_last_raw;
static uint32_t s_position_glitches;
static uint8_t  s_position_valid;
static uint8_t  s_position_loop;
static int16_t  s_position_setpoint;   /* 请求里的相对量（i16，±30000） */
static int32_t  s_position_origin;     /* 进入位置环那一刻的绝对计数 */
static int32_t  s_position_target;     /* 绝对目标 = origin + 相对量 */
/* 位置环没有"位置域积分"：串级后静摩擦由内环（速度环）积分去顶，位置域不积分。 */

/* 由 AppTasks_CreateAll 在调度器启动前调用：此时还没有别的任务，不需要临界区，
 * 也不能依赖只对已启动内核成立的原语。 */
void MotorService_Init(void)
{
    (void)memset(s_motors, 0, sizeof(s_motors));
    s_bench_current        = 0;
    s_bench_motor_id       = MOTOR_BENCH_DEFAULT_ID;
    s_bench_pulse_until_ms = 0u;
    s_bench_tick_until_ms  = 0u;
    s_bench_frames_sent    = 0u;
    s_bench_overrun_stops  = 0u;
    s_bench_clamp_count    = 0u;
    s_bench_overrun_flag   = 0u;
    s_bench_tick_active    = 0u;
    s_speed_loop           = 0u;
    s_speed_setpoint       = 0;
    s_speed_measured       = 0;
    s_speed_integral       = 0.0f;
    s_speed_updates        = 0u;
    s_speed_saturated      = 0u;
    s_position_counts      = 0;
    s_position_last_raw    = 0u;
    s_position_glitches    = 0u;
    s_position_valid       = 0u;
    s_position_loop        = 0u;
    s_position_setpoint    = 0;
    s_position_origin      = 0;
    s_position_target      = 0;
}

void MotorService_OnCanFrame(const CanRawFrame_t *frame)
{
    uint16_t base = (uint16_t)DJI_MOTOR_FEEDBACK_ID_BASE;
    uint8_t  index;

    if ((frame == 0) || (frame->std_id <= base))
    {
        return;
    }
    index = (uint8_t)(frame->std_id - base - 1u);   /* 0x201 -> 0 */
    if (index >= MOTOR_SERVICE_MAX_MOTORS)
    {
        return;
    }
    if (frame->dlc != DJI_MOTOR_FRAME_BYTES)
    {
        return;   /* 长度不对就不解：宁可漏一帧，也不要把半个字段当数据 */
    }

    taskENTER_CRITICAL();
    DjiMotor_UnpackFeedback(frame->data, &s_motors[index].raw);

    /* 多圈展开：13 位计数在 8191->0 回绕，直接相减会得到 ±8191 的假跳变。
     * 取最短方向的带符号增量：把差值截到 13 位，最高位为 1 就减 8192。
     * 只在 ID 1（台架那台）上累积——多台车时每台都要一份状态。 */
    if (index == 0u)
    {
        uint16_t raw_angle = s_motors[index].raw.angle_counts;

        if (s_position_valid == 0u)
        {
            s_position_last_raw = raw_angle;
            s_position_valid    = 1u;
        }
        else
        {
            int32_t delta = (int32_t)((uint32_t)(raw_angle - s_position_last_raw) & 0x1FFFu);

            if ((delta & 0x1000) != 0)
            {
                delta -= 0x2000;          /* 13 位补码 -> 带符号 */
            }
            if ((delta > MOTOR_POSITION_GLITCH_COUNTS) ||
                (delta < -MOTOR_POSITION_GLITCH_COUNTS))
            {
                s_position_glitches += 1u;   /* 物理不可能的单帧跳变：计数但不并进去 */
            }
            else
            {
                s_position_counts += delta;
            }
            s_position_last_raw = raw_angle;
        }
    }

    s_motors[index].std_id     = frame->std_id;
    s_motors[index].last_ts_us = frame->rx_timestamp_us;
    s_motors[index].frames    += 1u;
    s_motors[index].seen       = 1u;
    taskEXIT_CRITICAL();
}

uint8_t MotorService_GetFeedback(uint8_t motor_id, MotorServiceFeedback_t *out, uint32_t now_us)
{
    uint8_t  index;
    uint8_t  seen;
    uint32_t last_ts;

    if ((out == 0) || (motor_id < 1u) || (motor_id > MOTOR_SERVICE_MAX_MOTORS))
    {
        return 0u;
    }
    index = (uint8_t)(motor_id - 1u);

    taskENTER_CRITICAL();
    (void)memcpy(&out->raw, &s_motors[index].raw, sizeof(out->raw));
    out->std_id = s_motors[index].std_id;
    out->frames = s_motors[index].frames;
    last_ts     = s_motors[index].last_ts_us;
    seen        = s_motors[index].seen;
    taskEXIT_CRITICAL();

    out->age_ms = seen ? Timebase_ElapsedUs(last_ts, now_us) / 1000u : 0u;
    out->online = (uint8_t)((seen != 0u) &&
                            (Timebase_ElapsedUs(last_ts, now_us) < (MOTOR_FEEDBACK_TIMEOUT_MS * 1000u)));
    return seen;
}

int16_t MotorService_BenchSetCurrent(uint8_t motor_id, int16_t current_raw)
{
    int16_t  value = current_raw;
    uint32_t now   = Timebase_NowMs();

    if (value > (int16_t)MOTOR_BENCH_CURRENT_LIMIT_RAW)
    {
        value = (int16_t)MOTOR_BENCH_CURRENT_LIMIT_RAW;
        s_bench_clamp_count += 1u;
    }
    if (value < (int16_t)(-MOTOR_BENCH_CURRENT_LIMIT_RAW))
    {
        value = (int16_t)(-MOTOR_BENCH_CURRENT_LIMIT_RAW);
        s_bench_clamp_count += 1u;
    }
    if (motor_id < 1u)
    {
        motor_id = MOTOR_BENCH_DEFAULT_ID;
    }

    taskENTER_CRITICAL();
    s_bench_current        = value;
    s_bench_motor_id       = motor_id;
    s_bench_pulse_until_ms = now + MOTOR_BENCH_PULSE_MS;
    s_bench_tick_until_ms  = now + MOTOR_BENCH_PULSE_MS + MOTOR_BENCH_ZERO_HOLD_MS;
    s_bench_tick_active    = 1u;
    s_bench_overrun_flag   = 0u;
    taskEXIT_CRITICAL();

    /* 唯一裁决处：把窗口登记进去（见 system_service.h）。 */
    SystemService_GrantOutputPulse(s_bench_pulse_until_ms);

    /* 必须叫醒 TX 任务：它没有脉冲时睡在 portMAX_DELAY 上，不会自己发现窗口开了。 */
    CanService_WakeTxTask();
    return value;
}

int16_t MotorService_BenchSetSpeed(int16_t setpoint_rpm)
{
    int16_t  value = setpoint_rpm;
    uint32_t now   = Timebase_NowMs();

    if (value > (int16_t)MOTOR_BENCH_SPEED_SETPOINT_MAX)
    {
        value = (int16_t)MOTOR_BENCH_SPEED_SETPOINT_MAX;
    }
    if (value < (int16_t)(-MOTOR_BENCH_SPEED_SETPOINT_MAX))
    {
        value = (int16_t)(-MOTOR_BENCH_SPEED_SETPOINT_MAX);
    }

    taskENTER_CRITICAL();
    /* 积分**只在"进入环"或"给定变了"时清**。
     * 第一版每次 op=4 都清积分，而上位机每 200ms 刷新一次授权——等于每秒清 5 次，
     * 环退化成纯 P：1500 给定稳在 1060、4000 稳在 3541（比例误差 0.5*err 正好对上实测输出）。
     * "刷新授权"与"重新起调"是两件事，不能混。 */
    if ((s_speed_loop == 0u) || (s_speed_setpoint != value))
    {
        s_speed_integral = 0.0f;
    }
    s_speed_loop       = 1u;
    s_speed_setpoint   = value;
    s_bench_motor_id   = MOTOR_BENCH_DEFAULT_ID;
    s_bench_pulse_until_ms = now + MOTOR_BENCH_PULSE_MS;
    s_bench_tick_until_ms  = now + MOTOR_BENCH_PULSE_MS + MOTOR_BENCH_ZERO_HOLD_MS;
    s_bench_tick_active    = 1u;
    s_bench_overrun_flag   = 0u;
    taskEXIT_CRITICAL();

    SystemService_GrantOutputPulse(s_bench_pulse_until_ms);
    CanService_WakeTxTask();
    return value;
}

int16_t MotorService_BenchSetPosition(int16_t setpoint_counts)
{
    int16_t  value = setpoint_counts;
    uint32_t now   = Timebase_NowMs();

    if (value > (int16_t)MOTOR_POSITION_SETPOINT_MAX)
    {
        value = (int16_t)MOTOR_POSITION_SETPOINT_MAX;
    }
    if (value < (int16_t)(-MOTOR_POSITION_SETPOINT_MAX))
    {
        value = (int16_t)(-MOTOR_POSITION_SETPOINT_MAX);
    }

    taskENTER_CRITICAL();
    if (s_position_loop == 0u)
    {
        s_position_origin = s_position_counts;   /* 进入位置环时记原点：给定是"相对移动量" */
    }
    if ((s_position_setpoint != value) || (s_position_loop == 0u))
    {
        s_speed_integral = 0.0f;   /* 目标变了 = 重新起调（刷新授权不清） */
    }
    s_position_loop     = 1u;
    s_speed_loop        = 0u;
    s_position_setpoint = value;
    s_position_target   = s_position_origin + (int32_t)value;
    s_bench_motor_id    = MOTOR_BENCH_DEFAULT_ID;
    s_bench_pulse_until_ms = now + MOTOR_BENCH_PULSE_MS;
    s_bench_tick_until_ms  = now + MOTOR_BENCH_PULSE_MS + MOTOR_BENCH_ZERO_HOLD_MS;
    s_bench_tick_active    = 1u;
    s_bench_overrun_flag   = 0u;
    taskEXIT_CRITICAL();

    SystemService_GrantOutputPulse(s_bench_pulse_until_ms);
    CanService_WakeTxTask();
    return value;
}

void MotorService_BenchStop(void)
{
    uint32_t now = Timebase_NowMs();

    taskENTER_CRITICAL();
    s_bench_current       = 0;
    s_speed_loop          = 0u;                                       /* STOP 同时退出两个环 */
    s_speed_integral      = 0.0f;
    s_speed_setpoint      = 0;
    s_position_loop       = 0u;
    s_position_origin     = 0;
    s_position_target     = 0;
    s_bench_pulse_until_ms = now;                                     /* 命令立即过期 */
    s_bench_tick_until_ms  = now + MOTOR_BENCH_ZERO_HOLD_MS;          /* 但继续送零帧 */
    s_bench_tick_active    = 1u;
    taskEXIT_CRITICAL();

    SystemService_RevokeOutputPulse();
    CanService_WakeTxTask();   /* 让 TX 任务立刻发一帧全零，而不是等下一个通知 */
}

uint8_t MotorService_BenchWantsTick(void)
{
    uint32_t now = Timebase_NowMs();

    return (uint8_t)((s_bench_tick_active != 0u) &&
                     ((int32_t)(now - s_bench_tick_until_ms) < 0));
}

/* 控制步伐的最大可信周期：超过它说明调度被长时间阻塞，本拍不积分（避免积分器被一次异常踢飞）。 */
#define MOTOR_CONTROL_DT_MAX_US  10000u

void MotorService_ControlStep(uint32_t now_us, uint32_t dt_us)
{
    uint8_t  data[DJI_MOTOR_FRAME_BYTES];
    int16_t  slots[4];
    uint8_t  index;
    uint8_t  allowed;
    int16_t  command;
    uint32_t now_ms;
    float    dt_s;

    (void)now_us;                 /* 节拍时间戳由 ControlTick 记录；窗口判据用毫秒时间轴 */
    now_ms = Timebase_NowMs();    /* 全工程唯一毫秒时间来源，与授权窗口同一时基 */

    /* 实测周期转秒：首拍（dt=0）与异常长间隔都不积分。控制器不再假设 1ms。 */
    if ((dt_us == 0u) || (dt_us > MOTOR_CONTROL_DT_MAX_US))
    {
        dt_s = 0.0f;
    }
    else
    {
        dt_s = (float)dt_us * 0.000001f;
    }

    if (MotorService_BenchWantsTick() == 0u)
    {
        return;
    }

    allowed = (uint8_t)SystemService_OutputAllowed();

    taskENTER_CRITICAL();

    /* 速度环（L4）：1kHz 定步长 PI + 限幅 + 抗积分饱和。
     * 反馈直接用电调上报的转速——省掉自己差分，也避开量化噪声。 */
    if (s_speed_loop != 0u)
    {
        float err;
        float kp = (float)MOTOR_BENCH_SPEED_KP_X100 / 100.0f;
        float ki = (float)MOTOR_BENCH_SPEED_KI_X100 / 100.0f;
        float out;
        uint8_t index_meas = (uint8_t)(s_bench_motor_id - 1u);

        if (index_meas >= MOTOR_SERVICE_MAX_MOTORS)
        {
            index_meas = 0u;
        }
        s_speed_measured = s_motors[index_meas].raw.speed_rpm;
        err  = (float)s_speed_setpoint - (float)s_speed_measured;
        out  = (kp * err) + s_speed_integral;

        s_speed_saturated = 0u;
        if (out > (float)MOTOR_BENCH_CURRENT_LIMIT_RAW)
        {
            out = (float)MOTOR_BENCH_CURRENT_LIMIT_RAW;
            s_speed_saturated = 1u;
        }
        if (out < (float)(-MOTOR_BENCH_CURRENT_LIMIT_RAW))
        {
            out = (float)(-MOTOR_BENCH_CURRENT_LIMIT_RAW);
            s_speed_saturated = 1u;
        }

        /* 抗积分饱和：只在没被限幅时继续积分；被限幅就把积分拉回到限幅边界。 */
        if (s_speed_saturated != 0u)
        {
            s_speed_integral = out - (kp * err);
        }
        else
        {
            s_speed_integral += (ki * err) * dt_s;
        }
        s_speed_updates += 1u;
        s_bench_current  = (int16_t)out;
    }
    else if (s_position_loop != 0u)
    {
        /* 串级：位置误差 -> 限幅速度给定 -> 速度环 -> 电流。
         * 内环就是上面那个速度环的同一套增益与积分（s_speed_integral 共用）。 */
        float kp_pos = (float)MOTOR_BENCH_POS_KP_X100 / 100.0f;
        float kp     = (float)MOTOR_BENCH_SPEED_KP_X100 / 100.0f;
        float ki     = (float)MOTOR_BENCH_SPEED_KI_X100 / 100.0f;
        float pos_err;
        float speed_cmd;
        float sp_err;
        float out;
        uint8_t index_meas = (uint8_t)(s_bench_motor_id - 1u);
        int16_t measured;

        if (index_meas >= MOTOR_SERVICE_MAX_MOTORS)
        {
            index_meas = 0u;
        }
        measured = s_motors[index_meas].raw.speed_rpm;
        s_speed_measured = measured;

        /* 外环：位置误差 -> 速度给定（带限幅） */
        pos_err   = (float)(s_position_target - s_position_counts);
        speed_cmd = kp_pos * pos_err;
        if (speed_cmd > (float)MOTOR_BENCH_POS_SPEED_LIMIT_RPM)
        {
            speed_cmd = (float)MOTOR_BENCH_POS_SPEED_LIMIT_RPM;
        }
        if (speed_cmd < (float)(-MOTOR_BENCH_POS_SPEED_LIMIT_RPM))
        {
            speed_cmd = (float)(-MOTOR_BENCH_POS_SPEED_LIMIT_RPM);
        }
        s_speed_setpoint = (int16_t)speed_cmd;

        /* 内环：速度 PI */
        sp_err = speed_cmd - (float)measured;
        out    = (kp * sp_err) + s_speed_integral;

        s_speed_saturated = 0u;
        if (out > (float)MOTOR_BENCH_CURRENT_LIMIT_RAW)
        {
            out = (float)MOTOR_BENCH_CURRENT_LIMIT_RAW;
            s_speed_saturated = 1u;
        }
        if (out < (float)(-MOTOR_BENCH_CURRENT_LIMIT_RAW))
        {
            out = (float)(-MOTOR_BENCH_CURRENT_LIMIT_RAW);
            s_speed_saturated = 1u;
        }
        if (s_speed_saturated != 0u)
        {
            s_speed_integral = out - (kp * sp_err);
        }
        else
        {
            s_speed_integral += (ki * sp_err) * dt_s;
        }

        /* 脱困偏置：还想动但几乎没动，说明卡在静摩擦上——给一个确定的推一下，
         * 别等积分慢慢爬（积分爬的过程正好是粘滑的来源之一）。偏置本身 < 死区，靠叠加生效。 */
        if ((s_speed_setpoint > 100) && (measured < 50))
        {
            out += (float)MOTOR_BENCH_STICK_BOOST_RAW;
        }
        else if ((s_speed_setpoint < -100) && (measured > -50))
        {
            out -= (float)MOTOR_BENCH_STICK_BOOST_RAW;
        }
        if (out > (float)MOTOR_BENCH_CURRENT_LIMIT_RAW)
        {
            out = (float)MOTOR_BENCH_CURRENT_LIMIT_RAW;
        }
        if (out < (float)(-MOTOR_BENCH_CURRENT_LIMIT_RAW))
        {
            out = (float)(-MOTOR_BENCH_CURRENT_LIMIT_RAW);
        }

        s_speed_updates += 1u;
        s_bench_current  = (int16_t)out;
    }

    command = s_bench_current;
    index   = (uint8_t)(s_bench_motor_id - 1u);
    if ((allowed == 0u) || ((int32_t)(now_ms - s_bench_pulse_until_ms) >= 0))
    {
        /* 窗口过期或输出许可失效：强制清零，并记一次"过冲停止"。 */
        if (command != 0)
        {
            s_bench_overrun_stops += 1u;
            s_bench_overrun_flag = 1u;
        }
        command = 0;
        s_bench_current = 0;
        s_bench_pulse_until_ms = now_ms;
    }
    if (index > 3u)
    {
        index = 0u;   /* 只有 0x200 组（ID 1-4）能带命令 */
    }
    taskEXIT_CRITICAL();

    slots[0] = 0; slots[1] = 0; slots[2] = 0; slots[3] = 0;
    slots[index] = command;
    DjiMotor_PackControlFrame(data, slots);

    CanService_SubmitCan1Frame(DJI_MOTOR_CONTROL_ID_LOW, data, DJI_MOTOR_FRAME_BYTES);
    s_bench_frames_sent += 1u;
}

void MotorService_GetBenchDiag(MotorServiceBenchDiag_t *out)
{
    uint32_t now;

    if (out == 0)
    {
        return;
    }
    now = Timebase_NowMs();

    taskENTER_CRITICAL();
    out->current_raw   = s_bench_current;
    out->frames_sent   = s_bench_frames_sent;
    out->overrun_stops = s_bench_overrun_stops;
    out->clamp_count   = s_bench_clamp_count;
    out->active        = (uint8_t)((s_bench_tick_active != 0u) &&
                                   ((int32_t)(now - s_bench_tick_until_ms) < 0));
    out->pulse_ms_left = ((int32_t)(now - s_bench_pulse_until_ms) < 0)
        ? (s_bench_pulse_until_ms - now) : 0u;
    out->flags = 0u;
    if (SystemService_OutputAllowed() != 0)
    {
        out->flags |= (uint8_t)MOTOR_BENCH_FLAG_OUTPUT_ALLOWED;
    }
    if (s_bench_current != 0)
    {
        out->flags |= (uint8_t)MOTOR_BENCH_FLAG_NONZERO;
    }
    if (s_bench_overrun_flag != 0u)
    {
        out->flags |= (uint8_t)MOTOR_BENCH_FLAG_OVERRUN_STOP;
    }
    if (s_speed_loop != 0u)
    {
        out->flags |= (uint8_t)MOTOR_BENCH_FLAG_SPEED_LOOP;
    }
    if (s_position_loop != 0u)
    {
        out->flags |= (uint8_t)MOTOR_BENCH_FLAG_POS_LOOP;
    }
    if (s_position_glitches != 0u)
    {
        out->flags |= (uint8_t)MOTOR_BENCH_FLAG_POS_GLITCH;
    }
    out->loop_updates      = s_speed_updates;
    out->setpoint_rpm      = s_speed_setpoint;
    out->measured_rpm      = s_speed_measured;
    out->speed_loop        = s_speed_loop;
    out->position_loop     = s_position_loop;
    out->position_counts   = s_position_counts;
    out->position_setpoint = s_position_target;   /* 绝对目标，便于上位机直接算误差 */
    out->position_glitches = s_position_glitches;
    out->saturated         = s_speed_saturated;
    taskEXIT_CRITICAL();
}
