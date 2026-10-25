/* 本底盘电机绑定、几何、方向及控制默认参数。 */
#include "chassis_control_config.h"

/* 四台M3508+C620绑定CAN2。转子侧控制的gear_ratio为1，实际减速比仅在底盘逆解层换算。 */
const DjiMotorConfig_t CHASSIS_WHEEL_CONFIG[CHASSIS_WHEEL_COUNT] = {
    { /* 左前 ID1 */
        .bus = 2u, .model = DJI_MOTOR_M3508_C620, .esc_id = 1u,
        .drive_mode = DJI_MOTOR_DRIVE_CURRENT, .control_side = DJI_MOTOR_ROTOR_SIDE,
        .position_feedback = DJI_MOTOR_POSITION_CONTINUOUS,
        .direction = CHASSIS_WHEEL1_DIRECTION, .gear_ratio = 1.0f, .shaft_zero_rad = 0.0f,
        .max_speed_rad_s = CHASSIS_MOTOR_SPEED_LIMIT_RAD_S, .max_position_rad = 1000.0f,
        .position_speed_limit_rad_s = CHASSIS_MOTOR_SPEED_LIMIT_RAD_S, .max_command_raw = 16384,
        .power_model = &DJI_POWER_MODEL_M3508_C620,
        .speed_pid = {.kp = 0.004f, .ki = 0.0f, .kd = 0.0f, .derivative_tau_s = 0.0f},
        .position_pid = {.kp = 1.0f, .ki = 0.0f, .kd = 0.0f, .derivative_tau_s = 0.0f}
    },
    { /* 左后 ID2 */
        .bus = 2u, .model = DJI_MOTOR_M3508_C620, .esc_id = 2u,
        .drive_mode = DJI_MOTOR_DRIVE_CURRENT, .control_side = DJI_MOTOR_ROTOR_SIDE,
        .position_feedback = DJI_MOTOR_POSITION_CONTINUOUS,
        .direction = CHASSIS_WHEEL2_DIRECTION, .gear_ratio = 1.0f, .shaft_zero_rad = 0.0f,
        .max_speed_rad_s = CHASSIS_MOTOR_SPEED_LIMIT_RAD_S, .max_position_rad = 1000.0f,
        .position_speed_limit_rad_s = CHASSIS_MOTOR_SPEED_LIMIT_RAD_S, .max_command_raw = 16384,
        .power_model = &DJI_POWER_MODEL_M3508_C620,
        .speed_pid = {.kp = 0.004f, .ki = 0.0f, .kd = 0.0f, .derivative_tau_s = 0.0f},
        .position_pid = {.kp = 1.0f, .ki = 0.0f, .kd = 0.0f, .derivative_tau_s = 0.0f}
    },
    { /* 右后 ID3 */
        .bus = 2u, .model = DJI_MOTOR_M3508_C620, .esc_id = 3u,
        .drive_mode = DJI_MOTOR_DRIVE_CURRENT, .control_side = DJI_MOTOR_ROTOR_SIDE,
        .position_feedback = DJI_MOTOR_POSITION_CONTINUOUS,
        .direction = CHASSIS_WHEEL3_DIRECTION, .gear_ratio = 1.0f, .shaft_zero_rad = 0.0f,
        .max_speed_rad_s = CHASSIS_MOTOR_SPEED_LIMIT_RAD_S, .max_position_rad = 1000.0f,
        .position_speed_limit_rad_s = CHASSIS_MOTOR_SPEED_LIMIT_RAD_S, .max_command_raw = 16384,
        .power_model = &DJI_POWER_MODEL_M3508_C620,
        .speed_pid = {.kp = 0.004f, .ki = 0.0f, .kd = 0.0f, .derivative_tau_s = 0.0f},
        .position_pid = {.kp = 1.0f, .ki = 0.0f, .kd = 0.0f, .derivative_tau_s = 0.0f}
    },
    { /* 右前 ID4 */
        .bus = 2u, .model = DJI_MOTOR_M3508_C620, .esc_id = 4u,
        .drive_mode = DJI_MOTOR_DRIVE_CURRENT, .control_side = DJI_MOTOR_ROTOR_SIDE,
        .position_feedback = DJI_MOTOR_POSITION_CONTINUOUS,
        .direction = CHASSIS_WHEEL4_DIRECTION, .gear_ratio = 1.0f, .shaft_zero_rad = 0.0f,
        .max_speed_rad_s = CHASSIS_MOTOR_SPEED_LIMIT_RAD_S, .max_position_rad = 1000.0f,
        .position_speed_limit_rad_s = CHASSIS_MOTOR_SPEED_LIMIT_RAD_S, .max_command_raw = 16384,
        .power_model = &DJI_POWER_MODEL_M3508_C620,
        .speed_pid = {.kp = 0.004f, .ki = 0.0f, .kd = 0.0f, .derivative_tau_s = 0.0f},
        .position_pid = {.kp = 1.0f, .ki = 0.0f, .kd = 0.0f, .derivative_tau_s = 0.0f}
    }
};
