#ifndef APP_USER_SERVICE_MOTOR_SERVICE_H
#define APP_USER_SERVICE_MOTOR_SERVICE_H

#include <stdint.h>

#include "can_raw_slot.h"
#include "dji_motor_codec.h"

/* 电机服务（P6a）：DJI 反馈的解码/保留（只读），以及**唯一的非零输出路径**（台架）。
 *
 * 读：CAN1 RX ISR -> Raw Slot -> 解析任务 -> MotorService_OnCanFrame -> 最新值 -> 0x50 只读入口。
 * 写：0x50 op=1 -> MotorService_BenchSetCurrent -> 脉冲 -> CAN1 0x200 -> 电调。
 *
 * "脉冲"就是这里的授权模型（2026-09-24 定）：**一次设定只换来一个 500ms 的窗口**，
 * 窗口内每 1ms 发一帧命令；过期自动清零并多送 200ms 零帧。它替代了"进入台架模式/记得退出模式"
 * 那套状态机——需要不断刷新才是安全的，忘记刷新最坏只转 0.5s。 */

#define MOTOR_SERVICE_MAX_MOTORS        8u     /* DJI 反馈 ID 段 0x201..0x208 */
#define MOTOR_FEEDBACK_TIMEOUT_MS       100u   /* 超过这个年龄算离线 */

/* 台架电流硬上限（固件钳位，主机改不了）。
 * 2026-09-24 第一轮 = 500（约 3% 满量程）；真机实测只到 -15..0 rpm，起不来。
 * 经甲方同意抬到 2000（约 12%）继续做 L3 静态曲线。**放大包线必须留痕**：改这个数要更新记录。 */
#define MOTOR_BENCH_CURRENT_LIMIT_RAW   2000
#define MOTOR_BENCH_PULSE_MS            500u   /* 一次 op=1 的授权时长 */
#define MOTOR_BENCH_ZERO_HOLD_MS        200u   /* 脉冲结束后继续送零帧的时长（电调期望稳定命令流） */
#define MOTOR_BENCH_DEFAULT_ID          1u     /* 台架上接的是 ID 1 */

typedef struct
{
    uint8_t               online;      /* 1 = 最近 100ms 内收到过 */
    uint16_t              std_id;
    DjiMotorFeedbackRaw_t raw;
    uint32_t              frames;
    uint32_t              age_ms;
} MotorServiceFeedback_t;

#define MOTOR_BENCH_FLAG_OUTPUT_ALLOWED 0x01u
#define MOTOR_BENCH_FLAG_NONZERO        0x02u
#define MOTOR_BENCH_FLAG_OVERRUN_STOP   0x04u
#define MOTOR_BENCH_FLAG_SPEED_LOOP     0x08u   /* 当前是速度环在给量，不是开环电流 */
#define MOTOR_BENCH_FLAG_POS_LOOP       0x10u   /* 当前是位置环在给量 */
#define MOTOR_BENCH_FLAG_POS_GLITCH     0x20u   /* 多圈累积期间出现过不可能的单帧增量 */

/* ---- 台架闭环（L4 第一步）：速度环 ----
 * 只做速度环：C620 自己上报转速，不需要先做多圈累积；位置环要等 §8.2 的前置件。
 *
 * 空载现实的**预测**（写在这里，等实测打脸或验证）：这台电机空载只有"不转"与
 * "自由转速(~4850rpm)"两个平衡点，死区约 500~1000 raw。所以速度环在空载下注定要在
 * 死区附近来回：一旦转到自由转速，误差变负、环把电流退到摩擦以下、电机掉回死区、
 * 误差又变正…… 因此本环在空载下的价值不是"调速质量"，而是：
 *   环的代码路径、限幅与抗积分饱和、方向、以及"能停"；调速质量等有负载再评。
 *
 * 单位：给定与反馈都是**转子 rpm**（上位机若要输出轴 rpm 自己除减速比）。
 * 增益折成整数存：kp = x100/100 raw/rpm，ki = x100/100 raw/(rpm·s)。 */
#define MOTOR_BENCH_SPEED_KP_X100     50      /* 0.50 raw/rpm */
#define MOTOR_BENCH_SPEED_KI_X100     100     /* 1.00 raw/(rpm*s) */
#define MOTOR_BENCH_SPEED_SETPOINT_MAX 6000

/* ---- 多圈角度累积（L4 位置环的前置件）----
 * C620 只给 13 位单圈计数（0..8191，**转子侧**），多圈必须自己按方向与回绕展开：
 *   delta = (raw - last) & 0x1FFF；若最高位为 1 则减 0x2000 => 最短方向的带符号增量。
 * 为什么必须做：单圈计数在 8191->0 处回绕，直接相减会得到 ±8191 的假跳变。 */
#define MOTOR_POSITION_GLITCH_COUNTS  2000    /* 单帧增量超过它 = 物理不可能（4800rpm≈655/ms） */
#define MOTOR_POSITION_SETPOINT_MAX   30000   /* i16 之内，约 ±3.6 圈转子 */

/* ---- 位置环 = 串级（2026-09-24 实测后改的）----
 * 直接"位置误差 -> 电流"的 PI 在空载下是粘滑极限环（实测误差 ±2~2.5 万计数、输出反复打限幅）：
 * 静摩擦要顶过死区才动，一动又没有任何阻尼消耗动能。所以改成串级：
 *     位置误差 --kp_pos--> 限幅速度给定 --（已验过的速度环）--> 电流
 * 用速度限幅把动能管住，静摩擦由内环积分去顶；再加一个"脱困偏置"避免等积分慢慢爬。 */
#define MOTOR_BENCH_POS_KP_X100       12      /* 外环：0.12 rpm per count（8192 计数 -> 983 rpm） */
#define MOTOR_BENCH_POS_SPEED_LIMIT_RPM 1500  /* 速度给定限幅：这就是"管住动能"的那一道 */
#define MOTOR_BENCH_STICK_BOOST_RAW   350     /* 想在动但几乎不动时的脱困偏置（< 死区，靠内环叠加） */

/* op=5：设定位置环给定（转子多圈计数）并授权一个新窗口。返回实际生效的给定（已限幅）。 */
int16_t MotorService_BenchSetPosition(int16_t setpoint_counts);

/* op=4：设定速度环给定（转子 rpm）并授权一个新窗口。返回实际生效的给定（已限幅）。 */
int16_t MotorService_BenchSetSpeed(int16_t setpoint_rpm);

typedef struct
{
    int16_t  current_raw;      /* 当前命令（已钳位） */
    uint32_t frames_sent;      /* 已提交的 0x200 帧数（含全零帧） */
    uint32_t overrun_stops;    /* 窗口过期/许可失效导致强制清零的次数 */
    uint32_t clamp_count;
    uint32_t pulse_ms_left;
    uint32_t loop_updates;     /* 环迭代次数（速度环或位置环） */
    int16_t  setpoint_rpm;
    int16_t  measured_rpm;
    int32_t  position_counts;  /* 多圈累积（转子计数，可正可负） */
    int32_t  position_setpoint;
    uint32_t position_glitches;
    uint8_t  active;           /* 1 = 还在命令窗口内（含结束后的零帧保持段） */
    uint8_t  flags;
    uint8_t  speed_loop;       /* 1 = 速度环在给量 */
    uint8_t  position_loop;    /* 1 = 位置环在给量 */
    uint8_t  saturated;        /* 1 = 上一次环输出被限幅 */
} MotorServiceBenchDiag_t;

void    MotorService_Init(void);
void    MotorService_OnCanFrame(const CanRawFrame_t *frame);
uint8_t MotorService_GetFeedback(uint8_t motor_id, MotorServiceFeedback_t *out, uint32_t now_us);

/* 设定台架电流并授予一个新窗口。返回**实际生效**的值（越界钳位到 ±LIMIT）。 */
int16_t MotorService_BenchSetCurrent(uint8_t motor_id, int16_t current_raw);

/* 立即清零并撤销窗口（op=2 与故障路径用）。 */
void    MotorService_BenchStop(void);

/* 1 = 台架脉冲窗口还开着，控制步伐应当推进命令帧。 */
uint8_t MotorService_BenchWantsTick(void);

/* 由 ControlTick 的控制组合（AppTasks_ControlStep）每拍调用：计算并提交 0x200 命令帧。
 * dt_us 是实测控制周期（首拍为 0），窗口过期会在这里清零并计数。 */
void    MotorService_ControlStep(uint32_t now_us, uint32_t dt_us);

void    MotorService_GetBenchDiag(MotorServiceBenchDiag_t *out);

#endif /* APP_USER_SERVICE_MOTOR_SERVICE_H */
