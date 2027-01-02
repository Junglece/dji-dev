/* 无HAL/RTOS依赖的六轴姿态、安装变换与固定零偏处理。 */
#include "attitude_mahony.h"
#include <math.h>
#include <string.h>

#define GRAVITY_MPS2 9.80665f

/* 归一化 WXYZ，退化时回到单位四元数。 */
static void Mahony_NormalizeQuat(float q[4])
{
    float norm = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    uint8_t i;
    if (norm < 1.0e-9f)
    {
        q[0] = 1.0f;
        q[1] = 0.0f;
        q[2] = 0.0f;
        q[3] = 0.0f;
        return;
    }
    for (i = 0u; i < 4u; ++i)
        q[i] /= norm;
}

/* out=a⊗b，允许输出与任一输入为同一个数组。 */
static void Mahony_MulQuat(const float a[4], const float b[4], float out[4])
{
    float w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    float x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    float y = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    float z = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
    out[0] = w;
    out[1] = x;
    out[2] = y;
    out[3] = z;
}

/* 旋转向量(rad)变成增量四元数。 */
static void Mahony_ExpToQuat(const float r[3], float out[4])
{
    float angle = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    float scale;
    if (angle < 1.0e-9f)
    {
        out[0] = 1.0f;
        out[1] = 0.5f * r[0];
        out[2] = 0.5f * r[1];
        out[3] = 0.5f * r[2];
        Mahony_NormalizeQuat(out);
        return;
    }
    scale = sinf(0.5f * angle) / angle;
    out[0] = cosf(0.5f * angle);
    out[1] = r[0] * scale;
    out[2] = r[1] * scale;
    out[3] = r[2] * scale;
}

/* 重力只确定倾角。首次按 ZYX 顺序取 Yaw = 0，构造 q_pitch ⊗ q_roll。 */
static int Mahony_AlignFromGravity(MahonyState_t *state, const float accel[3])
{
    float *q = state->quaternion_wxyz;
    float yz = sqrtf(accel[1] * accel[1] + accel[2] * accel[2]);
    float half_roll, half_pitch, cr, sr, cp, sp;
    if (!(accel[0] * accel[0] + yz * yz >= 1.0e-6f))
        return 0;

    half_roll = (yz > 0.0f) ? 0.5f * atan2f(-accel[1], -accel[2]) : 0.0f;
    half_pitch = 0.5f * atan2f(accel[0], yz);
    cr = cosf(half_roll);
    sr = sinf(half_roll);
    cp = cosf(half_pitch);
    sp = sinf(half_pitch);
    q[0] = cp * cr;
    q[1] = cp * sr;
    q[2] = sp * cr;
    q[3] = -sp * sr;
    Mahony_NormalizeQuat(q);
    state->flags = MAHONY_FLAG_VALID | MAHONY_FLAG_INITIAL_ALIGNMENT;
    return 1;
}

/* 只初始化显式状态；配置和安装矩阵由设备源码提供。 */
void Mahony_Init(MahonyState_t *state)
{
    memset(state, 0, sizeof(*state));
    state->quaternion_wxyz[0] = 1.0f;
}

/* 固定零偏扣除和安装变换只影响融合输入，不修改对外发布的原始测量。 */
int Mahony_Update(MahonyState_t *state, const MahonyConfig_t *config, const float gyro_sensor_rad_s[3],
                  const float accel_sensor_mps2[3], const float gyro_bias_rad_s[3], float dt_s)
{
    float gyro_body[3], accel_body[3], rotation_rad[3], delta_quaternion[4], measured_gravity[3], predicted_gravity[3], gravity_error[3];
    float norm, correction_gain, gravity_deviation, accel_weight;
    float *q = state->quaternion_wxyz;
    uint8_t i, j;
    state->flags &= MAHONY_FLAG_VALID;
    /* 零偏与原始陀螺数据同属芯片轴，必须先扣除，再旋转到参考系。 */
    for (i = 0u; i < 3u; ++i)
    {
        gyro_body[i] = 0.0f;
        accel_body[i] = 0.0f;
        for (j = 0u; j < 3u; ++j)
        {
            gyro_body[i] += config->sensor_to_body[i][j] * (gyro_sensor_rad_s[j] - gyro_bias_rad_s[j]);
            accel_body[i] += config->sensor_to_body[i][j] * accel_sensor_mps2[j];
        }
    }
    memcpy(state->gyro_body_rad_s, gyro_body, sizeof(gyro_body));
    if (!(state->flags & MAHONY_FLAG_VALID))
        return Mahony_AlignFromGravity(state, accel_body);
    if (!(dt_s > 0.0f) || (dt_s > config->max_dt_s))
        return 0;

    /* 陀螺积分：q ← q⊗exp(gyro_body·dt/2)。 */
    for (i = 0u; i < 3u; ++i)
        rotation_rad[i] = gyro_body[i] * dt_s;
    Mahony_ExpToQuat(rotation_rad, delta_quaternion);
    Mahony_MulQuat(q, delta_quaternion, q);
    Mahony_NormalizeQuat(q);

    norm = sqrtf(accel_body[0] * accel_body[0] + accel_body[1] * accel_body[1] + accel_body[2] * accel_body[2]);
    if ((norm < 1.0e-3f) || !(config->tau_acc_s > 0.0f))
        return 1;
    for (i = 0u; i < 3u; ++i)
        measured_gravity[i] = accel_body[i] / norm;
    /* Z 向下机体系中，静止比力为 -R(q)^T·ez。 */
    predicted_gravity[0] = -2.0f * (q[1] * q[3] - q[0] * q[2]);
    predicted_gravity[1] = -2.0f * (q[2] * q[3] + q[0] * q[1]);
    predicted_gravity[2] = -(1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]));
    gravity_error[0] = measured_gravity[1] * predicted_gravity[2] - measured_gravity[2] * predicted_gravity[1];
    gravity_error[1] = measured_gravity[2] * predicted_gravity[0] - measured_gravity[0] * predicted_gravity[2];
    gravity_error[2] = measured_gravity[0] * predicted_gravity[1] - measured_gravity[1] * predicted_gravity[0];
    gravity_deviation = fabsf(norm - GRAVITY_MPS2);
    if (gravity_deviation <= config->gate_lo_mps2)
        accel_weight = 1.0f;
    else if (gravity_deviation >= config->gate_hi_mps2)
        accel_weight = 0.0f;
    else
        accel_weight = (config->gate_hi_mps2 - gravity_deviation) / (config->gate_hi_mps2 - config->gate_lo_mps2);
    if (accel_weight < 1.0f)
        state->flags |= MAHONY_FLAG_GATED;
    correction_gain = accel_weight / config->tau_acc_s;
    /* 运动加速度可能被误认成重力，只渐进修正，不硬重置已有航向。 */
    for (i = 0u; i < 3u; ++i)
        rotation_rad[i] = gravity_error[i] * correction_gain * dt_s;
    Mahony_ExpToQuat(rotation_rad, delta_quaternion);
    Mahony_MulQuat(q, delta_quaternion, q);
    Mahony_NormalizeQuat(q);
    return 1;
}

/* ZYX 欧拉角供控制及显示使用；航向在 ±π 处回绕。 */
void Quaternion_ToEuler(const float q[4], float euler_rad[3])
{
    float yaw_x = (q[0] * q[0] - q[2] * q[2]) + (q[1] * q[1] - q[3] * q[3]);
    float yaw_y = 2.0f * (q[0] * q[3] + q[1] * q[2]);
    float pitch = 2.0f * (q[0] * q[2] - q[3] * q[1]);
    if (pitch > 1.0f)
        pitch = 1.0f;
    if (pitch < -1.0f)
        pitch = -1.0f;
    euler_rad[1] = asinf(pitch);
    /* 机体 X 轴恰好竖直时无法区分航向和横滚，约定航向为零，保留等效横滚。 */
    if (yaw_x == 0.0f && yaw_y == 0.0f)
    {
        euler_rad[0] = atan2f(2.0f * q[0] * q[1], q[0] * q[0] - q[1] * q[1]);
        euler_rad[2] = 0.0f;
        return;
    }
    euler_rad[0] = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]));
    euler_rad[2] = atan2f(yaw_y, yaw_x);
}
