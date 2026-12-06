#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include <stdint.h>

enum { DJI_MOTOR_SLOT_COUNT = 4, DJI_MOTOR_GM6020_VOLTAGE_MAX_RAW = 25000 };
typedef enum { DJI_MOTOR_M, DJI_MOTOR_GM } DjiMotorGroup_e;
typedef enum { DJI_MOTOR_M3508_C620, DJI_MOTOR_GM6020, DJI_MOTOR_M2006_C610 } DjiMotorModel_e;
typedef enum { DJI_MOTOR_DRIVE_VOLTAGE, DJI_MOTOR_DRIVE_CURRENT } DjiMotorDriveMode_e;
typedef enum { DJI_MOTOR_ROTOR_SIDE, DJI_MOTOR_SHAFT_SIDE } DjiMotorControlSide_e;
typedef enum { DJI_MOTOR_POSITION_CONTINUOUS, DJI_MOTOR_POSITION_SINGLE_TURN } DjiMotorPositionFeedback_e;
typedef enum { DJI_MOTOR_STOP, DJI_MOTOR_SPEED, DJI_MOTOR_POSITION, DJI_MOTOR_EFFORT } DjiMotorMode_e;
typedef enum { DJI_MOTOR_SPEED_PID, DJI_MOTOR_POSITION_PID } DjiMotorPidLoop_e;

typedef struct
{
    uint8_t bus; /* 0 = CAN1, 1 = CAN2. */
    DjiMotorGroup_e group;
    uint8_t slot; /* 0..3 correspond to physical ESC IDs 1..4. */
} DjiMotorAddress_t;

typedef struct
{
    float kp, ki, kd;
} DjiMotorPidConfig_t;

/* P = c0 + c1*x + c2*w + c3*x*w + c4*x*x + c5*w*w.
 * x is raw command times command_to_input, w is rotor speed in rad/s. */
typedef struct
{
    float command_to_input;
    float c0, c1, c2, c3, c4, c5;
} DjiMotorPowerModel_t;

typedef struct
{
    int8_t direction; /* Output shaft relative to rotor, +/-1. */
    float gear_ratio, shaft_zero_rad; /* Rotor/output ratio, zero for unknown on rotor-side axes. */
    DjiMotorControlSide_e control_side;
    DjiMotorPositionFeedback_e position_feedback;
    float max_speed_rad_s, max_position_rad, position_speed_limit_rad_s;
    int16_t max_command_raw;
    uint8_t power_limit_enabled;
    const DjiMotorPowerModel_t *power_model; /* Static override, NULL selects the model default. */
    DjiMotorPidConfig_t speed_pid, position_pid; /* Optional startup gains. */
} DjiMotorConfig_t;

typedef struct
{
    DjiMotorMode_e mode;
    float target_speed_rad_s, target_position_rad, target_effort;
    DjiMotorPidConfig_t speed_pid, position_pid;
} DjiMotorControlData_t;

#define DJI_MOTOR_STATE_VALID_SHAFT       (1u << 0)
#define DJI_MOTOR_STATE_VALID_TEMPERATURE (1u << 1)
typedef struct
{
    uint32_t rx_timestamp_us, feedback_reads, valid_mask;
    uint16_t encoder_counts;
    int16_t speed_rpm_raw, current_raw;
    int64_t motor_position_counts;
    float motor_position_rad, motor_single_turn_rad, motor_speed_rad_s;
    float shaft_position_rad, shaft_speed_rad_s, temperature_c;
} DjiMotorStateData_t;

typedef struct
{
    uint32_t timestamp_us;
    float speed_reference_rad_s, effort_before_power_limit, effort_after_power_limit;
    int16_t command_before_power_limit_raw, command_after_power_limit_raw;
    uint8_t online;
} DjiMotorOutputData_t;

/* Initialize one fixed slot before the scheduler, or from the owning control task.
 * Start in STOP; gains are copied from Config (zero if omitted). */
/* Init validates the address. Other operations require a valid configured address. */
int DjiMotor_Init(DjiMotorAddress_t address, DjiMotorModel_e model,
                  DjiMotorDriveMode_e drive, const DjiMotorConfig_t *config);

#define DJI_MOTOR_FEEDBACK_TIMEOUT_US 100000u
#define DJI_MOTOR_SPEED_KP_MAX 50.0f
#define DJI_MOTOR_SPEED_KI_MAX 20.0f
#define DJI_MOTOR_SPEED_KD_MAX 5.0f
#define DJI_MOTOR_POSITION_KP_MAX 1000.0f
#define DJI_MOTOR_POSITION_KI_MAX 1000.0f
#define DJI_MOTOR_POSITION_KD_MAX 100.0f
typedef struct
{
    float requested_w, applied_w, scale;
    uint8_t online_count, valid, feasible;
} DjiMotorPowerResult_t;

/* Runtime writes, feedback and submission belong to one control task.
 * Call UpdateFeedback every cycle for each initialized motor. It owns timeout and recovery.
 * Writes calculate immediately, dt is in us and targets use the configured control side.
 * To maintain a closed loop, call the same setter each cycle even for an unchanged target. */
int DjiMotor_UpdateFeedback(DjiMotorAddress_t address);
int DjiMotor_SetPidSpeed(DjiMotorAddress_t address, float speed_rad_s, uint32_t dt_us);
int DjiMotor_SetPidPosition(DjiMotorAddress_t address, float position_rad, uint32_t dt_us);
/* 本拍位置串级的归一化前馈 [-1,1]，与速度 PID 一起限幅并判断积分饱和。 */
int DjiMotor_SetPidPositionWithFeedforward(DjiMotorAddress_t address, float position_rad,
                                         uint32_t dt_us, float feedforward);
int DjiMotor_SetEffort(DjiMotorAddress_t address, float effort);
int DjiMotor_SetPid(DjiMotorAddress_t address, DjiMotorPidLoop_e loop, float kp, float ki, float kd);
void DjiMotor_Stop(DjiMotorAddress_t address);

/* One shared budget in W. Zero bypasses power scaling. */
int DjiMotor_SetPowerLimit(float watts);
/* Apply the budget and submit both buses; zero permission submits zeros.
 * Optional power_out receives this calculation's complete result, not a TX-completion report.
 * The owning Service stores/publishes it. NULL skips power telemetry calculations. */
int DjiMotor_Submit(int output_enabled, DjiMotorPowerResult_t *power_out);

/* Task-context snapshots. State is available after the first feedback, including when stale. */
int DjiMotor_GetState(DjiMotorAddress_t address, DjiMotorStateData_t *out);
int DjiMotor_GetControl(DjiMotorAddress_t address, DjiMotorControlData_t *out);
int DjiMotor_GetOutput(DjiMotorAddress_t address, DjiMotorOutputData_t *out);

#endif
