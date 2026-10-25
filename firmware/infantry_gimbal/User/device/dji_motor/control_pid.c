/* 设备私有纯C PID，实测dt和独立状态，不操作硬件。 */
#include "control_pid.h"
#include <math.h>

/* 圆周差取最短方向；period=0时保持普通PID的减法结果。 */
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

/* 初始化增益和输出包线，清除历史。 */
void DjiMotorPid_Init(DjiMotorPid_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    if (pid == 0)
    {
        return;
    }
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->derivative_tau_s = 0.0f;
    pid->input_period = 0.0f;
    DjiMotorPid_Reset(pid);
}

/* 清积分与微分历史，保留参数。 */
void DjiMotorPid_Reset(DjiMotorPid_t *pid)
{
    if (pid == 0)
    {
        return;
    }
    pid->integral = 0.0f;
    pid->prev_measured = 0.0f;
    pid->filtered_derivative = 0.0f;
    pid->have_prev = 0u;
}

/* 按实测dt执行条件积分与测量微分，返回限幅输出。 */
float DjiMotorPid_Step(DjiMotorPid_t *pid, float setpoint, float measured, float dt_s)
{
    float err;
    float derivative = 0.0f;
    float out;
    uint8_t integral_ok;
    uint8_t saturated = 0u;

    if (pid == 0)
    {
        return 0.0f;
    }

    err = WrapDifference(setpoint - measured, pid->input_period);
    if (!isfinite(err))
    {
        DjiMotorPid_Reset(pid);
        return 0.0f;
    }
    integral_ok = (dt_s > 0.0f) ? 1u : 0u;

    if (integral_ok != 0u)
    {
        if (pid->have_prev != 0u)
        {
            derivative = WrapDifference(measured - pid->prev_measured, pid->input_period) / dt_s;
            if (!isfinite(derivative))
            {
                DjiMotorPid_Reset(pid);
                return 0.0f;
            }
            if (pid->derivative_tau_s > 0.0f)
            {
                float alpha = dt_s / (pid->derivative_tau_s + dt_s);
                pid->filtered_derivative += alpha * (derivative - pid->filtered_derivative);
                derivative = pid->filtered_derivative;
            }
        }
        pid->prev_measured = measured;
        pid->have_prev = 1u;
    }

    /* Ki=0 时是真正的 P/PD，不保留积分记忆，也不通过限幅产生隐藏积分。 */
    if (pid->ki == 0.0f)
    {
        pid->integral = 0.0f;
    }
    out = (pid->kp * err) + pid->integral - (pid->kd * derivative);

    if (out > pid->out_max)
    {
        out = pid->out_max;
        saturated = 1u;
    }
    if (out < pid->out_min)
    {
        out = pid->out_min;
        saturated = 1u;
    }

    if ((integral_ok != 0u) && (pid->ki != 0.0f))
    {
        /* 条件积分：饱和时只允许有助于退出饱和的误差继续积分。 */
        if ((saturated == 0u) || ((out >= pid->out_max) && (err < 0.0f)) ||
            ((out <= pid->out_min) && (err > 0.0f)))
        {
            pid->integral += (pid->ki * err) * dt_s;
            if (pid->integral > pid->out_max)
            {
                pid->integral = pid->out_max;
            }
            if (pid->integral < pid->out_min)
            {
                pid->integral = pid->out_min;
            }
        }
    }

    return out;
}
