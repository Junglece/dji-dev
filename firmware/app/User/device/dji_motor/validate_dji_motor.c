/* 单电机配置、模式目标和PID参数的范围校验。 */
#include "validate_dji_motor.h"
#include <math.h>

/* 所有写入口与PC目录使用同一组PID范围。 */
int DjiMotorValidate_IsPidValid(const DjiMotorPidConfig_t *pid, DjiMotorPidLoop_e loop)
{
    float kp = loop == DJI_MOTOR_SPEED_PID ? DJI_MOTOR_SPEED_KP_MAX : DJI_MOTOR_POSITION_KP_MAX;
    float ki = loop == DJI_MOTOR_SPEED_PID ? DJI_MOTOR_SPEED_KI_MAX : DJI_MOTOR_POSITION_KI_MAX;
    float kd = loop == DJI_MOTOR_SPEED_PID ? DJI_MOTOR_SPEED_KD_MAX : DJI_MOTOR_POSITION_KD_MAX;
    return pid && (unsigned)loop <= DJI_MOTOR_POSITION_PID &&
           /* 双侧有限边界同时排除NaN与正负无穷。 */
           pid->kp >= 0.0f && pid->kp <= kp && pid->ki >= 0.0f && pid->ki <= ki &&
           pid->kd >= 0.0f && pid->kd <= kd && pid->derivative_tau_s >= 0.0f &&
           pid->derivative_tau_s <= DJI_MOTOR_DERIVATIVE_TAU_MAX_S;
}

/* 校验固定装配事实；减速比未知时只能控制转子侧。 */
int DjiMotorValidate_IsConfigValid(const DjiMotorConfig_t *config, int16_t protocol_limit)
{
    /* 总线与可选功率模型必须匹配本实例。 */
    if (!(config && config->bus >= 1u && config->bus <= 2u &&
           (!config->power_model || (DjiMotorPower_IsModelValid(config->power_model) &&
            config->power_model->motor_model == config->model &&
            config->power_model->drive_mode == config->drive_mode))))
        return 0;

    /* 机械方向、控制侧与角度参考；输出轴控制要求已知减速比。 */
    if (!((config->direction == 1 || config->direction == -1) &&
           (unsigned)config->control_side <= DJI_MOTOR_SHAFT_SIDE &&
           (unsigned)config->position_feedback <= DJI_MOTOR_POSITION_SINGLE_TURN &&
           (config->position_feedback != DJI_MOTOR_POSITION_SINGLE_TURN ||
            config->control_side == DJI_MOTOR_ROTOR_SIDE) &&
           isfinite(config->gear_ratio) && config->gear_ratio >= 0.0f &&
           (config->control_side != DJI_MOTOR_SHAFT_SIDE || config->gear_ratio > 0.0f) &&
           isfinite(config->shaft_zero_rad)))
        return 0;

    /* 控制侧的目标范围，以及位置外环允许给出的最大速度。 */
    if (!(isfinite(config->max_speed_rad_s) && config->max_speed_rad_s > 0.0f &&
           isfinite(config->max_position_rad) && config->max_position_rad > 0.0f &&
           config->position_speed_limit_rad_s > 0.0f &&
           config->position_speed_limit_rad_s <= config->max_speed_rad_s))
        return 0;

    /* 两环增益与原始命令包线。 */
    return DjiMotorValidate_IsPidValid(&config->speed_pid, DJI_MOTOR_SPEED_PID) &&
           DjiMotorValidate_IsPidValid(&config->position_pid, DJI_MOTOR_POSITION_PID) &&
           config->max_command_raw > 0 && config->max_command_raw <= protocol_limit;
}

/* 模式、各目标均检查；不因当前STOP就放过一个非法候选值。 */
int DjiMotorValidate_IsRequestValid(const DjiMotorConfig_t *config, const DjiMotorRequest_t *request)
{
    return config && request && (unsigned)request->mode <= DJI_MOTOR_EFFORT &&
           request->speed_rad_s <= config->max_speed_rad_s &&
           request->speed_rad_s >= -config->max_speed_rad_s &&
           request->position_rad <= config->max_position_rad &&
           request->position_rad >= -config->max_position_rad &&
           (config->position_feedback != DJI_MOTOR_POSITION_SINGLE_TURN ||
            (request->position_rad >= 0.0f && request->position_rad < 6.28318530718f)) &&
           request->effort <= 1.0f && request->effort >= -1.0f;
}
