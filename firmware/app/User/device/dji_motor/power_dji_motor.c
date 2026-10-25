/* 大疆功率模型、组预算缩放及限后输出发布；不发送CAN或授予输出权。 */
#include "dji_motor.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

/* 多台指令同比缩放k后的总模型功率：A*k*k+B*k+C。 */
typedef struct
{
    float a, b, c;
} DjiMotorPowerPolynomial_t;

/* 输入为指令电流A和实测转子rad/s；不含APP分组和功率预算。 */
const DjiMotorPowerModel_t DJI_POWER_MODEL_M3508_C620 = {
    .motor_model = DJI_MOTOR_M3508_C620, .drive_mode = DJI_MOTOR_DRIVE_CURRENT,
    .command_to_input = 20.0f / 16384.0f,
    .constant_w = 1.01994012f, .input_linear = -0.00667557f,
    .speed_linear = -0.00060801f, .input_speed = 0.01563177f,
    .input_squared = 0.38979390f, .speed_squared = 0.00001769f
};

/* 只检查数学条件；型号和控制模式由实例配置校验绑定。 */
int DjiMotorPower_IsModelValid(const DjiMotorPowerModel_t *model)
{
    return model && isfinite(model->command_to_input) && model->command_to_input > 0.0f &&
        isfinite(model->constant_w) && isfinite(model->input_linear) &&
        isfinite(model->speed_linear) && isfinite(model->input_speed) &&
        isfinite(model->input_squared) && model->input_squared >= 0.0f &&
        isfinite(model->speed_squared);
}

/* 当前转速不随本拍缩放改变，故速度损耗全部归入常数项。 */
static void DjiMotorPower_Add(DjiMotorPowerPolynomial_t *sum, const DjiMotorPowerModel_t *model,
                       float command_raw, float rotor_speed_rad_s)
{
    float x = command_raw * model->command_to_input;
    float w = rotor_speed_rad_s;
    sum->a += model->input_squared * x * x;
    sum->b += model->input_linear * x + model->input_speed * x * w;
    sum->c += model->constant_w + model->speed_linear * w + model->speed_squared * w * w;
}

/* Horner形式计算总功率。 */
static float DjiMotorPower_Evaluate(const DjiMotorPowerPolynomial_t *sum, float scale)
{
    return (sum->a * scale + sum->b) * scale + sum->c;
}

/* 选择可行区间的右端，避免制动工况有两个正根时错误选择更小根。 */
static int DjiMotorPower_FindScale(const DjiMotorPowerPolynomial_t *sum, float limit_w, float *scale)
{
    float c, d, q, low, high;
    if (!scale) return 0;
    *scale = 0.0f;
    if (!sum || !isfinite(sum->a) || !isfinite(sum->b) || !isfinite(sum->c) ||
        sum->a < 0.0f || !isfinite(limit_w) || limit_w < 0.0f)
        return 0;
    if (DjiMotorPower_Evaluate(sum, 1.0f) <= limit_w)
    {
        *scale = 1.0f;
        return 1;
    }
    c = sum->c - limit_w;
    if (sum->a == 0.0f)
    {
        if (sum->b <= 0.0f || c > 0.0f) return 0;
        *scale = -c / sum->b;
        return 1;
    }
    d = sum->b * sum->b - 4.0f * sum->a * c;
    if (!isfinite(d) || d < 0.0f) return 0;
    /* 稳定求根：避免-b+sqrt(d)相消丢失小根。 */
    q = -0.5f * (sum->b + (sum->b >= 0.0f ? sqrtf(d) : -sqrtf(d)));
    if (q == 0.0f)
    {
        low = high = 0.0f;
    }
    else
    {
        low = q / sum->a;
        high = c / q;
        if (low > high)
        {
            float swap = low; low = high; high = swap;
        }
    }
    if (low > 1.0f || high < 0.0f) return 0;
    *scale = high > 1.0f ? 1.0f : high;
    return 1;
}

/* PID后处理显式成员组；先校验全组，非法时不修改任何电机输出。 */
int DjiMotor_LimitGroupPower(const DjiMotorPowerGroup_t *group, DjiMotorPowerResult_t *result)
{
    DjiMotorPowerPolynomial_t sum = {0.0f, 0.0f, 0.0f}, applied = {0.0f, 0.0f, 0.0f};
    uint8_t i, j;
    if (!result) return 0;
    memset(result, 0, sizeof(*result));
    result->scale = 1.0f;
    if (!group || !group->motors || group->count == 0u || group->count > DJI_MOTOR_MAX_INSTANCES ||
        group->enabled > 1u || !isfinite(group->limit_w) || group->limit_w < 0.0f)
        return 0;
    for (i = 0u; i < group->count; ++i)
    {
        DjiMotor_t *motor = group->motors[i];
        if (!motor || !motor->private_initialized || !motor->private_config.power_model) return 0;
        for (j = 0u; j < i; ++j)
            if (group->motors[j] == motor) return 0;
    }
    for (i = 0u; i < group->count; ++i)
    {
        DjiMotor_t *motor = group->motors[i];
        if (!motor->private_output.online) continue;
        ++result->online_count;
        DjiMotorPower_Add(&sum, motor->private_config.power_model,
            (float)motor->private_output.command_before_power_limit_raw,
            motor->private_feedback_state.motor_speed_rad_s);
    }
    result->valid = (uint8_t)(result->online_count == group->count);
    result->requested_w = DjiMotorPower_Evaluate(&sum, 1.0f);
    result->feasible = 1u;
    if (group->enabled && result->online_count)
        result->feasible = (uint8_t)DjiMotorPower_FindScale(&sum, group->limit_w, &result->scale);
    for (i = 0u; i < group->count; ++i)
    {
        DjiMotor_t *motor = group->motors[i];
        DjiMotorOutputData_t *output = &motor->private_output;
        output->effort_after_power_limit = output->effort_before_power_limit * result->scale;
        output->command_after_power_limit_raw = (int16_t)(output->command_before_power_limit_raw * result->scale);
        if (output->online)
            DjiMotorPower_Add(&applied, motor->private_config.power_model,
                (float)output->command_after_power_limit_raw, motor->private_feedback_state.motor_speed_rad_s);
        (void)xQueueOverwrite(motor->private_output_queue, output);
    }
    result->applied_w = DjiMotorPower_Evaluate(&applied, 1.0f);
    return 1;
}

