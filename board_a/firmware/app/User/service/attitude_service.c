#include "attitude_service.h"

#include <math.h>
#include <string.h>

#include "bb_imu.h"
#include "imu_estimator.h"
#include "timebase.h"

#include "FreeRTOS.h"
#include "task.h"

/* 优先级 6：与控制任务同级、高于采样服务(5)与 CAN 解析(4)。
 * 为什么比采样高：本任务由"IMU 每次发布"的通知驱动。若与采样同级，采样任务在一次唤醒里
 * 连发两帧（陀螺+加计）后继续循环，通知就被合并掉——实测合并率 10~11%。
 * 提到 6 之后每次发布都能立刻被消费，合并率就是这次实验要测的量。
 * 代价：每次唤醒的浮点解算会插在采样任务的两帧之间（实测 p95 仍远短于 1ms 周期）。
 * 注意：这偏离了 ADR-005 里"姿态与采样同级"的原始分工，采纳与否要看本次实验结果。 */
#define ATTITUDE_SERVICE_TASK_STACK_WORDS 512u
#define ATTITUDE_SERVICE_TASK_PRIORITY    (tskIDLE_PRIORITY + 6u)

static StaticTask_t s_task_control;
static StackType_t  s_task_stack[ATTITUDE_SERVICE_TASK_STACK_WORDS];
static TaskHandle_t s_task;

static volatile AttitudeServiceDiag_t s_diag;

static uint32_t s_last_gyro_ts_us;
static uint32_t s_last_acc_ts_us;
static uint32_t s_last_publish_sequence;
static uint8_t  s_have_sample;

/* 算法实现由这一个开关选择；服务里没有任何滤波常数。 */
static const ImuEstimator_t *AttitudeService_Estimator(void)
{
#if (ATTITUDE_SERVICE_ESTIMATOR_MAHONY == 0u) || (ATTITUDE_SERVICE_ESTIMATOR_MAHONY == 1u)
    return ImuEstimator_Get();
#else
    return ImuEstimator_GetSecondary();
#endif
}

static void Attitude_QuatToEuler(const float q[4], float e[3])
{
    float w = q[0], x = q[1], y = q[2], z = q[3];
    float sinr = 2.0f * ((w * x) + (y * z));
    float cosr = 1.0f - 2.0f * ((x * x) + (y * y));
    float sinp = 2.0f * ((w * y) - (z * x));
    float siny = 2.0f * ((w * z) + (x * y));
    float cosy = 1.0f - 2.0f * ((y * y) + (z * z));

    if (sinp > 1.0f) { sinp = 1.0f; }
    if (sinp < -1.0f) { sinp = -1.0f; }
    e[0] = atan2f(sinr, cosr);
    e[1] = asinf(sinp);
    e[2] = atan2f(siny, cosy);
}

/* ---- 自检用的度量：预测重力方向与测量方向之间的**弦长** |a - v| ----
 * 为什么不用 acos 夹角：夹角在误差接近 0 时导数发散，浮点噪声会让"误差单调减小"
 * 这类判据在零附近假失败（首版就是这么误判的，见实施记录）。
 * 弦长 = 2·sin(θ/2)，小误差下与 θ 成正比，处处连续可导。
 * 它只出现在自检里，不是滤波器的一部分，也不参与在线姿态计算；
 * 在线姿态的质量由上位机用 0x44 的加计 + 0x45 的四元数自行计算。 */
static float Attitude_ErrorChord(const float acc[3], const float q[4])
{
    float n = sqrtf((acc[0] * acc[0]) + (acc[1] * acc[1]) + (acc[2] * acc[2]));
    float a[3];
    float v[3];
    float d;
    float w = q[0], x = q[1], y = q[2], z = q[3];

    if (!(n > 1.0e-6f))
    {
        return 0.0f;
    }
    a[0] = acc[0] / n; a[1] = acc[1] / n; a[2] = acc[2] / n;
    v[0] = -2.0f * ((x * z) - (w * y));
    v[1] = -2.0f * ((y * z) + (w * x));
    v[2] = -(1.0f - 2.0f * ((x * x) + (y * y)));
    d = ((a[0] - v[0]) * (a[0] - v[0])) + ((a[1] - v[1]) * (a[1] - v[1]))
        + ((a[2] - v[2]) * (a[2] - v[2]));
    return sqrtf(d);
}

/* 自检专用入口（不属于算法契约）：只为验证"tau 参数真的生效"这类判据。 */
extern void     Mahony_SetParamsForTest(float tau_acc_s, float gate_lo, float gate_hi,
                                        uint8_t enable_gate, float max_dt_s);
extern uint32_t Mahony_GetHardResets(void);

#define SELFTEST_GATE_LO 0.4f
#define SELFTEST_GATE_HI 2.0f
#define SELFTEST_MAX_DT  0.1f

static void Selftest_SetTau(float tau)
{
    Mahony_SetParamsForTest(tau, SELFTEST_GATE_LO, SELFTEST_GATE_HI, 1u, SELFTEST_MAX_DT);
}

/* 让估计器先对齐到"倾斜 30°"的加计，再用真实重力喂它，观察误差如何衰减。 */
static float Selftest_Decay(const float acc_true[3], const float acc_tilt[3],
                            float tau_s, uint32_t steps, uint8_t *monotonic)
{
    const ImuEstimator_t *est = AttitudeService_Estimator();
    float q[4];
    float err0;
    float err;
    float prev;
    float gyro[3] = { 0.0f, 0.0f, 0.0f };
    uint32_t i;

    Selftest_SetTau(tau_s);
    (void)est->init(0.001f);
    est->reset_from_accel(acc_tilt);
    est->get_quat(q);
    err0 = Attitude_ErrorChord(acc_true, q);
    prev = err0;
    if (monotonic != 0)
    {
        *monotonic = 1u;
    }
    for (i = 0u; i < steps; ++i)
    {
        /* 让出 CPU：同优先级任务不会抢占本任务，所以不主动让出就等于采样整段停摆
         * （P7.3 实测 40ms 空洞）。每 64 步让一次，把空洞压到一次采样的量级，
         * 而自检的步数一项没减——判据强度不变，这才是这个坑的正确修法。 */
        if ((i % 64u) == 0u)
        {
            taskYIELD();
        }
        est->update(acc_true, gyro, 0.001f);
        est->get_quat(q);
        err = Attitude_ErrorChord(acc_true, q);
        if (monotonic != 0)
        {
            if (err > prev + 1.0e-6f)
            {
                *monotonic = 0u;
            }
        }
        prev = err;
    }
    return (err0 > 1.0e-6f) ? (err / err0) : -1.0f;
}

uint32_t AttitudeService_RunEstimatorSelfTest(float quat_a[4], float quat_b[4])
{
    const ImuEstimator_t *est = AttitudeService_Estimator();
    float acc_true[3] = { 0.0f, 0.0f, -9.80665f };
    float acc_tilt[3];
    float q[4];
    float gyro[3] = { 0.0f, 0.0f, 0.0f };
    float q_first[4];
    float norm;
    uint32_t mask = 0u;
    uint8_t monotonic = 0u;
    /* 20° 而不是 30°：策略里的硬复位阈值是 |e| > 0.5（约 28.6°），30° 正好压在刀口上，
     * 一个浮点舍入就能决定"走复位还是走修正"，会让判据变得不可复现。判据要的是
     * "误差是否单调衰减"，不需要贴着策略边界。 */
    float tilt = 20.0f * 3.14159265358979f / 180.0f;
    uint32_t i;
    TaskHandle_t self = xTaskGetCurrentTaskHandle();

    /* 自检必须**独占**估计器：它与在线姿态任务同优先级，FreeRTOS 的时间片会在两者之间
     * 切换；在线任务只要插进来喂一帧，两次"同输入"就不再是同输入。
     * 实测未加这道保护时 20 次自检里有 2 次 ⑦ 失败（mask=0x3F），两次四元数差到 3e-4
     * ——这不是浮点不确定，是状态共享。停住在线任务期间它只是收不到新姿态（台架命令）。 */
    if ((s_task != 0) && (s_task != self))
    {
        vTaskSuspend(s_task);
    }

    acc_tilt[0] = 9.80665f * sinf(tilt);
    acc_tilt[1] = 0.0f;
    acc_tilt[2] = -9.80665f * cosf(tilt);

    /* ① 符号：20° 初误差在 2·tau 内单调减小（符号错会立刻发散到 180°） */
    (void)Selftest_Decay(acc_true, acc_tilt, 2.0f, 4000u, &monotonic);
    if (monotonic != 0u)
    {
        mask |= (1u << 0);
    }

    /* ② 时间常数：t = tau 时误差降到 1/e（容许 0.33~0.41） */
    {
        float ratio = Selftest_Decay(acc_true, acc_tilt, 2.0f, 2000u, 0);
        if ((ratio >= 0.33f) && (ratio <= 0.41f))
        {
            mask |= (1u << 1);
        }
    }

    /* ③ tau 参数真的生效：tau=1s 在 1s 后的残差必须明显小于 tau=2s 的 */
    {
        float r1 = Selftest_Decay(acc_true, acc_tilt, 1.0f, 1000u, 0);
        float r2 = Selftest_Decay(acc_true, acc_tilt, 2.0f, 1000u, 0);
        if ((r1 >= 0.30f) && (r1 <= 0.45f) && (r2 > 0.55f) && (r1 < r2))
        {
            mask |= (1u << 2);
        }
    }

    /* ④ max_dt 超限整帧跳过：误差必须一动不动 */
    Selftest_SetTau(2.0f);
    (void)est->init(0.001f);
    est->reset_from_accel(acc_tilt);
    est->get_quat(q_first);
    est->update(acc_true, gyro, 0.5f);
    est->get_quat(q);
    if ((q[0] == q_first[0]) && (q[1] == q_first[1]) && (q[2] == q_first[2]) && (q[3] == q_first[3]))
    {
        mask |= (1u << 3);
    }

    /* ⑤ 非法输入不崩：NaN 加计、零加计、dt<=0 都不能改变四元数 */
    {
        float nan_acc[3];
        float zero_acc[3] = { 0.0f, 0.0f, 0.0f };
        uint8_t ok = 1u;

        nan_acc[0] = (float)NAN; nan_acc[1] = (float)NAN; nan_acc[2] = (float)NAN;
        est->get_quat(q_first);
        est->update(nan_acc, gyro, 0.001f);
        est->update(zero_acc, gyro, 0.001f);
        est->update(acc_true, gyro, 0.0f);
        est->update(acc_true, gyro, -1.0f);
        est->get_quat(q);
        for (i = 0u; i < 4u; ++i)
        {
            if (!(q[i] == q_first[i]))
            {
                ok = 0u;
            }
        }
        if (ok != 0u)
        {
            mask |= (1u << 4);
        }
    }

    /* ⑥ 两万步后仍是单位四元数（同时夹住 NaN） */
    Selftest_SetTau(2.0f);
    (void)est->init(0.001f);
    est->reset_from_accel(acc_true);
    for (i = 0u; i < 20000u; ++i)
    {
        /* 让出 CPU：同优先级任务不会抢占本任务，所以不主动让出就等于采样整段停摆
         * （P7.3 实测 40ms 空洞）。每 64 步让一次，把空洞压到一次采样的量级，
         * 而自检的步数一项没减——判据强度不变，这才是这个坑的正确修法。 */
        if ((i % 64u) == 0u)
        {
            taskYIELD();
        }
        gyro[2] = 0.1f;
        est->update(acc_true, gyro, 0.001f);
    }
    est->get_quat(q);
    norm = sqrtf((q[0] * q[0]) + (q[1] * q[1]) + (q[2] * q[2]) + (q[3] * q[3]));
    if (fabsf(norm - 1.0f) < 1.0e-3f)
    {
        mask |= (1u << 5);
    }

    /* ⑦ 同输入两次运行逐位相同 */
    {
        float a[4];
        float b[4];
        uint8_t same = 1u;

        for (i = 0u; i < 2u; ++i)
        {
            uint32_t k;
            float *out = (i == 0u) ? a : b;

            (void)est->init(0.001f);
            est->reset_from_accel(acc_tilt);
            for (k = 0u; k < 1000u; ++k)
            {
                float g[3];
                g[0] = 0.010f;
                g[1] = -0.020f;
                g[2] = 0.005f;
                est->update(acc_true, g, 0.001f);
            }
            est->get_quat(out);
        }
        for (i = 0u; i < 4u; ++i)
        {
            if (!(a[i] == b[i]))
            {
                same = 0u;
            }
        }
        if (same != 0u)
        {
            mask |= (1u << 6);
        }
        /* 把两次结果带出去：主机能看到"差在哪一位、差多少"，而不是只知道不相等。 */
        if (quat_a != 0)
        {
            for (i = 0u; i < 4u; ++i) { quat_a[i] = a[i]; }
        }
        if (quat_b != 0)
        {
            for (i = 0u; i < 4u; ++i) { quat_b[i] = b[i]; }
        }
    }

    /* 收尾：恢复默认参数，清 aligned 让主循环用下一帧新加计重新对齐 */
    Selftest_SetTau(2.0f);
    (void)est->init(0.001f);
    s_diag.aligned = 0u;
    s_diag.resets = Mahony_GetHardResets();

    if ((s_task != 0) && (s_task != self))
    {
        vTaskResume(s_task);
    }
    return mask;
}

static void AttitudeService_Run(void)
{
    const ImuEstimator_t *est = AttitudeService_Estimator();
    ImuSampleSnapshot_t imu;
    AttitudeData_t    attitude;

    for (;;)
    {
        uint32_t start_us;
        uint32_t elapsed_us;
        uint32_t published;
        float    gyro[3];
        float    acc[3];
        float   *acc_arg = 0;
        float    dt_s;
        uint8_t  new_accel;

        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        start_us = Timebase_NowUs();

        if (!ImuSampleBB_ReadLatest(&imu))
        {
            s_diag.read_failures += 1u;
            continue;
        }
        if ((imu.meta.valid_mask & (IMU_SAMPLE_VALID_GYRO | IMU_SAMPLE_VALID_ACCEL))
            != (IMU_SAMPLE_VALID_GYRO | IMU_SAMPLE_VALID_ACCEL))
        {
            s_diag.read_failures += 1u;   /* 加计还没就绪：不喂算法，也不发布假姿态 */
            continue;
        }

        /* 被通知合并掉的样本数：发布序号差 - 本次消费的 1 帧 */
        published = imu.meta.sequence - s_last_publish_sequence;
        if ((s_have_sample != 0u) && (published > 1u))
        {
            s_diag.coalesced += (published - 1u);
        }
        s_last_publish_sequence = imu.meta.sequence;

        if ((s_have_sample != 0u) && (imu.data.sample_timestamp_us == s_last_gyro_ts_us))
        {
            continue;   /* 只有加计更新、陀螺没动：没有新的一帧可推进 */
        }
        s_have_sample = 1u;
        /* 注意：s_last_gyro_ts_us 在下面算 dt 之后才更新，这里不能提前写。 */

        new_accel = (uint8_t)((imu.data.acc_timestamp_us != s_last_acc_ts_us) ? 1u : 0u);
        if (new_accel != 0u)
        {
            s_last_acc_ts_us = imu.data.acc_timestamp_us;
        }

        gyro[0] = imu.data.gyro_rad_s[0];
        gyro[1] = imu.data.gyro_rad_s[1];
        gyro[2] = imu.data.gyro_rad_s[2];
        acc[0] = imu.data.acc_mps2[0];
        acc[1] = imu.data.acc_mps2[1];
        acc[2] = imu.data.acc_mps2[2];

        /* dt 用"距上次已消费陀螺样本的实测时间"，而不是快照里的 sample_interval_us：
         * 通知会被合并（实测约 4%），若用单帧间隔积分，被合并那段时间的旋转就丢了。
         * 用经过时间 + 最新角速度是一阶近似，但**时间不丢失**，不会造成角速度标度偏差。 */
        dt_s = (s_last_gyro_ts_us != 0u)
            ? (float)Timebase_ElapsedUs(s_last_gyro_ts_us, imu.data.sample_timestamp_us) * 1.0e-6f
            : (float)imu.data.sample_interval_us * 1.0e-6f;
        s_last_gyro_ts_us = imu.data.sample_timestamp_us;
        if ((s_diag.aligned == 0u) || (s_diag.updates == 0u))
        {
            est->reset_from_accel(acc);
            s_diag.aligned = 1u;
            /* 上电对齐**不计入**硬复位：resets 的语义是"估计坏了被迫重对齐"，
             * 把开机对齐算进去会让这个数失去意义。 */
            acc_arg = 0;   /* 对齐已经用了这一帧加计，不再重复融合 */
        }
        else if (new_accel != 0u)
        {
            acc_arg = acc;   /* 每个新加计只融合一次 */
            s_diag.accel_fusions += 1u;
        }
        else
        {
            acc_arg = 0;     /* 这一帧没有新加计：只积分陀螺 */
        }

        if (dt_s > SELFTEST_MAX_DT)
        {
            s_diag.skipped_frames += 1u;   /* 空洞：整帧跳过（算法内部也会再判一次） */
        }
        est->update(acc_arg, gyro, dt_s);
        s_diag.updates += 1u;

        if ((est->get_flags() & IMU_ESTIMATOR_FLAG_GATED) != 0u)
        {
            s_diag.gated_frames += 1u;
        }
        s_diag.resets = Mahony_GetHardResets();

        (void)memset(&attitude, 0, sizeof(attitude));
        est->get_quat(attitude.quat_wxyz);
        Attitude_QuatToEuler(attitude.quat_wxyz, attitude.euler_rad);
        attitude.sample_ts_us = imu.data.sample_timestamp_us;
        attitude.estimator = ATTITUDE_SERVICE_ESTIMATOR_MAHONY;
        attitude.flags = est->get_flags();

        AttitudeBB_Publish(&attitude,
                           (s_diag.aligned != 0u)
                               ? (ATTITUDE_VALID_BASIC | ATTITUDE_VALID_ALIGNED)
                               : ATTITUDE_VALID_BASIC);

        elapsed_us = Timebase_ElapsedUs(start_us, Timebase_NowUs());
        if (elapsed_us > s_diag.exec_us_max)
        {
            s_diag.exec_us_max = elapsed_us;
        }
    }
}

static void AttitudeServiceTask(void *argument)
{
    (void)argument;

    s_task = xTaskGetCurrentTaskHandle();
    (void)AttitudeService_Estimator()->init(0.001f);

    /* 发布一次空快照：让"还没有姿态"在主机侧可见，而不是永远读不到主题。 */
    {
        AttitudeData_t empty;

        (void)memset(&empty, 0, sizeof(empty));
        AttitudeBB_Publish(&empty, 0u);
    }

    ImuSampleBB_SetNotifyTask((void *)s_task);
    AttitudeService_Run();
}

int AttitudeService_CreateTask(void)
{
    if (s_task != 0)
    {
        return 0;
    }

    (void)memset((void *)&s_diag, 0, sizeof(s_diag));
    s_diag.estimator_id = ATTITUDE_SERVICE_ESTIMATOR_MAHONY;

    s_task = xTaskCreateStatic(AttitudeServiceTask,
                               "Attitude",
                               ATTITUDE_SERVICE_TASK_STACK_WORDS,
                               0,
                               ATTITUDE_SERVICE_TASK_PRIORITY,
                               s_task_stack,
                               &s_task_control);
    return (s_task != 0) ? 1 : 0;
}

void AttitudeService_GetDiagnostics(AttitudeServiceDiag_t *out)
{
    if (out != 0)
    {
        taskENTER_CRITICAL();
        (void)memcpy(out, (const void *)&s_diag, sizeof(*out));
        taskEXIT_CRITICAL();
    }
}

uint32_t AttitudeService_GetStackFreeWords(void)
{
    if (s_task == 0)
    {
        return 0u;
    }
    return (uint32_t)uxTaskGetStackHighWaterMark(s_task);
}
