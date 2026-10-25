#include "imu_estimator.h"

#include <math.h>

/* Mahony 显式互补滤波（P7.3 基线）。
 * 规格见《02 架构与接口设计》§3.1，数学来自参考工程 underwater_robot：
 *   1) 陀螺积分  q <- q ⊗ exp(w·dt/2)
 *   2) 加计修正  v = -R(q)^T·ez；a = acc/|acc|；e = a × v；q <- q ⊗ exp(Kp·e·dt/2)，Kp = 1/tau_acc
 *
 * 坐标系：X 前 / Y 右 / Z 下，重力加速度 g_w = (0,0,+g)。
 * 加计测的是比力 f_b = -R^T·g_w，静止时 a = f_b/|f_b| = -R^T·ez，所以预测方向取 v = -R^T·ez，
 * 这样"姿态正确"就等价于 a == v。
 *
 * 符号为什么不用取反：这与经典写法（世界 Z 向上、加计测 +g、v = +R^T·ez）**逐位等价**——
 * a 与 v 同时变号，叉积 e = a × v 不变，因此修正增益照经典写就行。
 * 若把增量取反，会立刻发散到 180°（参考工程单测第 1 条就是这个）。
 *
 * 不做偏航修正：没有磁力计，ez 绕 z 轴旋转不改变 v，yaw 只由陀螺积分决定。
 * 这正是 02 §3.1 的"不修 yaw"。 */

#define MAHONY_GRAVITY_MPS2   9.80665f
#define MAHONY_HARD_RESET_RAD 0.5f      /* |e| 超过约 28.6° 且加计可信 -> 硬复位（策略常数，需实测复核） */

typedef struct
{
    float    q[4];              /* w,x,y,z；body -> world */
    float    tau_acc_s;
    float    gate_lo_mps2;
    float    gate_hi_mps2;
    uint8_t  enable_gate;
    float    max_dt_s;
    float    gyro_ts_s;
    uint8_t  flags;
    uint32_t hard_resets;
} Mahony_t;

static Mahony_t s_mahony = {
    { 1.0f, 0.0f, 0.0f, 0.0f }, 2.0f, 0.4f, 2.0f, 1u, 0.1f, 0.001f, 0u, 0u
};

static float Mahony_Sqrt(float x) { return sqrtf(x); }

static void Mahony_NormalizeQuat(float q[4])
{
    float norm = Mahony_Sqrt((q[0] * q[0]) + (q[1] * q[1]) + (q[2] * q[2]) + (q[3] * q[3]));

    if (norm < 1.0e-9f)
    {
        /* 数值退化：回到单位四元数，宁可丢姿态也不让 NaN 传下去 */
        q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
        return;
    }
    q[0] /= norm; q[1] /= norm; q[2] /= norm; q[3] /= norm;
}

/* out = a ⊗ b（都是 WXYZ）。允许 out 与 a 或 b 同一块内存。 */
static void Mahony_MulQuat(const float a[4], const float b[4], float out[4])
{
    float w = (a[0] * b[0]) - (a[1] * b[1]) - (a[2] * b[2]) - (a[3] * b[3]);
    float x = (a[0] * b[1]) + (a[1] * b[0]) + (a[2] * b[3]) - (a[3] * b[2]);
    float y = (a[0] * b[2]) - (a[1] * b[3]) + (a[2] * b[0]) + (a[3] * b[1]);
    float z = (a[0] * b[3]) + (a[1] * b[2]) - (a[2] * b[1]) + (a[3] * b[0]);

    out[0] = w; out[1] = x; out[2] = y; out[3] = z;
}

/* 把旋转向量 r（弧度）转成四元数 exp([r]x)。 */
static void Mahony_ExpToQuat(const float r[3], float out[4])
{
    float angle = Mahony_Sqrt((r[0] * r[0]) + (r[1] * r[1]) + (r[2] * r[2]));

    if (angle < 1.0e-9f)
    {
        out[0] = 1.0f; out[1] = 0.5f * r[0]; out[2] = 0.5f * r[1]; out[3] = 0.5f * r[2];
        Mahony_NormalizeQuat(out);
        return;
    }
    {
        float half = 0.5f * angle;
        float s = sinf(half) / angle;

        out[0] = cosf(half);
        out[1] = r[0] * s;
        out[2] = r[1] * s;
        out[3] = r[2] * s;
    }
}

static uint8_t Mahony_Init(float gyro_ts_s)
{
    s_mahony.gyro_ts_s = (gyro_ts_s > 0.0f) ? gyro_ts_s : 0.001f;
    s_mahony.q[0] = 1.0f; s_mahony.q[1] = 0.0f; s_mahony.q[2] = 0.0f; s_mahony.q[3] = 0.0f;
    s_mahony.flags = 0u;
    s_mahony.hard_resets = 0u;
    return 1u;
}

static void Mahony_ResetFromAccel(const float acc_mps2[3])
{
    float a[3];
    float norm;
    float dot;
    float axis[3];
    float s;

    if (acc_mps2 == 0)
    {
        return;
    }
    a[0] = acc_mps2[0]; a[1] = acc_mps2[1]; a[2] = acc_mps2[2];
    norm = Mahony_Sqrt((a[0] * a[0]) + (a[1] * a[1]) + (a[2] * a[2]));
    if (norm < 1.0e-3f)
    {
        return;   /* 加计不可信：不动姿态，也不置 VALID */
    }
    a[0] /= norm; a[1] /= norm; a[2] /= norm;

    /* 求把 a 转到 -ez（世界向下方向）的最短弧，yaw 取 0（无磁力计） */
    dot = -a[2];
    axis[0] = (a[1] * -1.0f) - (a[2] * 0.0f);
    axis[1] = (a[2] * 0.0f) - (a[0] * -1.0f);
    axis[2] = 0.0f;
    s = Mahony_Sqrt((axis[0] * axis[0]) + (axis[1] * axis[1]) + (axis[2] * axis[2]));

    if (s < 1.0e-6f)
    {
        if (dot > 0.0f)
        {
            s_mahony.q[0] = 1.0f; s_mahony.q[1] = 0.0f; s_mahony.q[2] = 0.0f; s_mahony.q[3] = 0.0f;
        }
        else
        {
            s_mahony.q[0] = 0.0f; s_mahony.q[1] = 1.0f; s_mahony.q[2] = 0.0f; s_mahony.q[3] = 0.0f;
        }
    }
    else
    {
        float angle = atan2f(s, dot);
        float half;
        float sn;

        axis[0] /= s; axis[1] /= s; axis[2] /= s;
        half = 0.5f * angle;
        sn = sinf(half);
        s_mahony.q[0] = cosf(half);
        s_mahony.q[1] = axis[0] * sn;
        s_mahony.q[2] = axis[1] * sn;
        s_mahony.q[3] = axis[2] * sn;
    }
    Mahony_NormalizeQuat(s_mahony.q);
    s_mahony.flags |= IMU_ESTIMATOR_FLAG_VALID;
    s_mahony.flags |= IMU_ESTIMATOR_FLAG_RESET;
}

static void Mahony_Update(const float acc_mps2[3], const float gyr_radps[3], float dt_s)
{
    float r[3];
    float dq[4];
    uint8_t flags = (uint8_t)(s_mahony.flags & (uint8_t)~(IMU_ESTIMATOR_FLAG_GATED | IMU_ESTIMATOR_FLAG_RESET));

    if ((gyr_radps == 0) || !(dt_s > 0.0f) || (dt_s > s_mahony.max_dt_s))
    {
        /* 空洞或非法 dt：整帧跳过。拿 5 秒的 dt 去积一个瞬时角速度会造出一个假姿态。 */
        s_mahony.flags = flags;
        return;
    }

    /* 1) 陀螺积分 */
    r[0] = gyr_radps[0] * dt_s;
    r[1] = gyr_radps[1] * dt_s;
    r[2] = gyr_radps[2] * dt_s;
    Mahony_ExpToQuat(r, dq);
    Mahony_MulQuat(s_mahony.q, dq, s_mahony.q);
    Mahony_NormalizeQuat(s_mahony.q);

    /* 2) 加计修正 */
    if ((acc_mps2 != 0) && (s_mahony.tau_acc_s > 0.0f))
    {
        float a[3];
        float norm;
        float v[3];
        float e[3];
        float kp = 1.0f / s_mahony.tau_acc_s;
        float qw = s_mahony.q[0], qx = s_mahony.q[1], qy = s_mahony.q[2], qz = s_mahony.q[3];

        norm = Mahony_Sqrt((acc_mps2[0] * acc_mps2[0]) + (acc_mps2[1] * acc_mps2[1])
                           + (acc_mps2[2] * acc_mps2[2]));
        if (norm > 1.0e-3f)
        {
            a[0] = acc_mps2[0] / norm; a[1] = acc_mps2[1] / norm; a[2] = acc_mps2[2] / norm;

            /* v = -R(q)^T·ez = -(R 的第三行) */
            v[0] = -2.0f * ((qx * qz) - (qw * qy));
            v[1] = -2.0f * ((qy * qz) + (qw * qx));
            v[2] = -(1.0f - 2.0f * ((qx * qx) + (qy * qy)));

            e[0] = (a[1] * v[2]) - (a[2] * v[1]);
            e[1] = (a[2] * v[0]) - (a[0] * v[2]);
            e[2] = (a[0] * v[1]) - (a[1] * v[0]);

            if (s_mahony.enable_gate != 0u)
            {
                float d = fabsf(norm - MAHONY_GRAVITY_MPS2);
                float scale;

                if (d <= s_mahony.gate_lo_mps2)
                {
                    scale = 1.0f;
                }
                else if (d >= s_mahony.gate_hi_mps2)
                {
                    scale = 0.0f;
                }
                else
                {
                    scale = (s_mahony.gate_hi_mps2 - d) / (s_mahony.gate_hi_mps2 - s_mahony.gate_lo_mps2);
                }
                if (scale < 1.0f)
                {
                    flags |= IMU_ESTIMATOR_FLAG_GATED;
                }
                kp *= scale;
            }

            /* 硬复位：估计与加计差了近 30° 且加计可信，说明姿态已经坏了（例如长时间空洞） */
            if ((kp > 0.0f) && (fabsf(e[0]) + fabsf(e[1]) + fabsf(e[2]) > MAHONY_HARD_RESET_RAD)
                && (fabsf(norm - MAHONY_GRAVITY_MPS2) <= s_mahony.gate_lo_mps2))
            {
                Mahony_ResetFromAccel(acc_mps2);
                s_mahony.hard_resets += 1u;
                s_mahony.flags = (uint8_t)(flags | IMU_ESTIMATOR_FLAG_RESET | IMU_ESTIMATOR_FLAG_VALID);
                return;
            }

            if (kp > 0.0f)
            {
                r[0] = e[0] * kp * dt_s;
                r[1] = e[1] * kp * dt_s;
                r[2] = e[2] * kp * dt_s;
                Mahony_ExpToQuat(r, dq);
                Mahony_MulQuat(s_mahony.q, dq, s_mahony.q);
                Mahony_NormalizeQuat(s_mahony.q);
            }
        }
    }

    s_mahony.flags = flags;
}

static void Mahony_GetQuat(float q[4])
{
    if (q != 0)
    {
        q[0] = s_mahony.q[0]; q[1] = s_mahony.q[1];
        q[2] = s_mahony.q[2]; q[3] = s_mahony.q[3];
    }
}

static uint8_t Mahony_GetFlags(void)
{
    return s_mahony.flags;
}

/* 自检专用：改参数与读计数。**不属于算法契约**（契约里没有调参入口），
 * 只给设备内自检用，保证"tau 参数真的生效"这类判据可以验证。 */
void Mahony_SetParamsForTest(float tau_acc_s, float gate_lo, float gate_hi, uint8_t enable_gate,
                             float max_dt_s)
{
    s_mahony.tau_acc_s = tau_acc_s;
    s_mahony.gate_lo_mps2 = gate_lo;
    s_mahony.gate_hi_mps2 = gate_hi;
    s_mahony.enable_gate = enable_gate;
    s_mahony.max_dt_s = max_dt_s;
}

uint32_t Mahony_GetHardResets(void)
{
    return s_mahony.hard_resets;
}

static const ImuEstimator_t s_mahony_estimator = {
    Mahony_Init,
    Mahony_ResetFromAccel,
    Mahony_Update,
    Mahony_GetQuat,
    Mahony_GetFlags,
    "mahony"
};

const ImuEstimator_t *ImuEstimator_Get(void)
{
    return &s_mahony_estimator;
}

const ImuEstimator_t *ImuEstimator_GetSecondary(void)
{
    return 0;   /* P7.5 的 VQF 适配填这里；正常固件不并列两套算法 */
}
