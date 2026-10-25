/* 本云台电机绑定、行程、方向和已选择的PID默认值。 */
#include "gimbal_control_config.h"

/* 惯性双环由APP拥有；上/中档使用相同参数。 */
const GimbalPidConfig_t YAW_SPEED_PID_CONFIG = {0.1f, 0.0f, 0.0f, 0.0f};
const GimbalPidConfig_t YAW_POSITION_PID_CONFIG = {100.0f, 0.0f, 5.0f, 0.0f};

/* yaw设备只接受APP双环算出的effort，不再运行编码器PID。 */
const DjiMotorConfig_t YAW_MOTOR_CONFIG = {
    .bus = 1u, .model = DJI_MOTOR_GM6020, .esc_id = 1u,
    .drive_mode = DJI_MOTOR_DRIVE_VOLTAGE, .control_side = DJI_MOTOR_SHAFT_SIDE,
    .direction = 1, .gear_ratio = 1.0f, .shaft_zero_rad = 0.0f,
    .max_speed_rad_s = YAW_MAX_SPEED_RAD_S, .max_position_rad = 1000.0f,
    .position_speed_limit_rad_s = YAW_MAX_SPEED_RAD_S, .max_command_raw = 16384
};

/* pitch绑定CAN2 GM6020 ID2；单圈绝对位置环串编码器速度环。实际增益以本配置及RAM目录为准。 */
const DjiMotorConfig_t PITCH_MOTOR_CONFIG = {
    .bus = 2u, .model = DJI_MOTOR_GM6020, .esc_id = 2u,
    .drive_mode = DJI_MOTOR_DRIVE_VOLTAGE, .control_side = DJI_MOTOR_ROTOR_SIDE,
    .position_feedback = DJI_MOTOR_POSITION_SINGLE_TURN,
    .direction = 1, .gear_ratio = 1.0f, .shaft_zero_rad = 0.0f,
    .max_speed_rad_s = PITCH_MAX_SPEED_RAD_S, .max_position_rad = 6.28318530718f,
    .position_speed_limit_rad_s = PITCH_MAX_SPEED_RAD_S, .max_command_raw = 16384,
    .speed_pid = {.kp = 0.03f, .ki = 0.0f, .kd = 0.0f, .derivative_tau_s = 0.0f},
    .position_pid = {.kp = 400.0f, .ki = 0.0f, .kd = 0.0f, .derivative_tau_s = 0.0f}
};
