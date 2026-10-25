/* APP惯性双环的条件积分、测量微分与圆周误差。 */
#include "gimbal_pid.h"
#include <math.h>
#include <string.h>

/* 圆周量取最短差，普通速度量直接相减。 */
static float WrapDifference(float value, float period)
{
    if (period > 0.0f && isfinite(value))
    {
        value = fmodf(value, period);
        if (value > period * 0.5f) value -= period;
        if (value < -period * 0.5f) value += period;
    }
    return value;
}

/* 同源校验运行期参数和源码默认值，NaN/Inf均拒绝。 */
int GimbalPid_IsConfigValid(const GimbalPidConfig_t *config, GimbalPidLoop_e loop)
{
    float kp = loop == GIMBAL_SPEED_PID ? GIMBAL_SPEED_KP_MAX : GIMBAL_POSITION_KP_MAX;
    float ki = loop == GIMBAL_SPEED_PID ? GIMBAL_SPEED_KI_MAX : GIMBAL_POSITION_KI_MAX;
    float kd = loop == GIMBAL_SPEED_PID ? GIMBAL_SPEED_KD_MAX : GIMBAL_POSITION_KD_MAX;
    return config && (unsigned)loop <= GIMBAL_POSITION_PID &&
           config->kp >= 0.0f && config->kp <= kp &&
           config->ki >= 0.0f && config->ki <= ki &&
           config->kd >= 0.0f && config->kd <= kd &&
           config->derivative_tau_s >= 0.0f &&
           config->derivative_tau_s <= GIMBAL_DERIVATIVE_TAU_MAX_S;
}

/* 停止、失效或零dt时由APP清除两环历史。 */
void GimbalPid_Reset(GimbalPid_t *pid)
{
    memset(pid, 0, sizeof(*pid));
}

/* 按测量微分、条件积分和对称限幅计算，不在参数变化时重置历史。 */
float GimbalPid_Step(GimbalPid_t *pid, const GimbalPidConfig_t *config, float target,
                 float measured, float dt_s, float limit, float period)
{
    float error = WrapDifference(target - measured, period);
    float derivative = 0.0f, output;
    int saturated;
    if (!isfinite(error))
    {
        GimbalPid_Reset(pid);
        return 0.0f;
    }
    if (dt_s > 0.0f)
    {
        if (pid->have_prev)
        {
            derivative = WrapDifference(measured - pid->prev_measured, period) / dt_s;
            if (!isfinite(derivative))
            {
                GimbalPid_Reset(pid);
                return 0.0f;
            }
            if (config->derivative_tau_s > 0.0f)
            {
                float alpha = dt_s / (config->derivative_tau_s + dt_s);
                pid->filtered_derivative += alpha * (derivative - pid->filtered_derivative);
                derivative = pid->filtered_derivative;
            }
        }
        pid->prev_measured = measured;
        pid->have_prev = 1u;
    }
    if (config->ki == 0.0f) pid->integral = 0.0f;
    output = config->kp * error + pid->integral - config->kd * derivative;
    saturated = output > limit || output < -limit;
    if (output > limit) output = limit;
    if (output < -limit) output = -limit;
    if (dt_s > 0.0f && config->ki != 0.0f &&
        (!saturated || (output >= limit && error < 0.0f) ||
                       (output <= -limit && error > 0.0f)))
    {
        pid->integral += (config->ki * error) * dt_s;
        if (pid->integral > limit) pid->integral = limit;
        if (pid->integral < -limit) pid->integral = -limit;
    }
    return output;
}
