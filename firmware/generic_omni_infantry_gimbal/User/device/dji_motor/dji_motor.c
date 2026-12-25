#include "dji_motor_config.h"
#include "board/board_can.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define TWO_PI 6.28318530718f
#define COUNTS_PER_TURN 8192
#define RAD_PER_COUNT (TWO_PI / COUNTS_PER_TURN)

typedef struct
{
    float integral, previous;
    uint8_t have_previous;
} PidHistory;

/* The control task owns writes. Critical sections cover published copies only. */
typedef struct
{
    DjiMotorConfig_t config;
    DjiMotorModel_e model;
    DjiMotorControlData_t control;
    DjiMotorStateData_t state;
    DjiMotorOutputData_t output;
    PidHistory speed, position;
    uint32_t feedback_sequence;
    uint8_t have_feedback;
} Motor;

typedef struct
{
    Motor slot[DJI_MOTOR_SLOT_COUNT];
    uint16_t command_id;
} CanGroup;

static CanGroup s_groups[CAN_BUS_COUNT][DJI_MOTOR_GM + 1u];
static float s_power_limit = DJI_MOTOR_DEFAULT_POWER_LIMIT_W;
static const DjiMotorPowerModel_t s_models[] = {
    [DJI_MOTOR_M3508_C620] = DJI_MOTOR_M3508_POWER_MODEL,
    [DJI_MOTOR_GM6020] = DJI_MOTOR_UNCALIBRATED_POWER_MODEL,
    [DJI_MOTOR_M2006_C610] = DJI_MOTOR_UNCALIBRATED_POWER_MODEL
};

static Motor *FindMotor(DjiMotorAddress_t address)
{
    Motor *motor = &s_groups[address.bus][address.group].slot[address.slot];
    return motor->config.max_command_raw ? motor : 0;
}

static float Clamp(float value, float limit)
{
    return fmaxf(-limit, fminf(value, limit));
}

/* Measured angles and circular targets are both single-turn. */
static float Difference(float value, int circular)
{
    if (!circular) return value;
    if (value > TWO_PI * 0.5f) return value - TWO_PI;
    if (value < -TWO_PI * 0.5f) return value + TWO_PI;
    return value;
}

static int PidValid(DjiMotorPidLoop_e loop, float kp, float ki, float kd)
{
    static const DjiMotorPidConfig_t maximum[] = {
        {DJI_MOTOR_SPEED_KP_MAX, DJI_MOTOR_SPEED_KI_MAX, DJI_MOTOR_SPEED_KD_MAX},
        {DJI_MOTOR_POSITION_KP_MAX, DJI_MOTOR_POSITION_KI_MAX, DJI_MOTOR_POSITION_KD_MAX}
    };
    return (unsigned)loop <= DJI_MOTOR_POSITION_PID &&
           kp >= 0.0f && kp <= maximum[loop].kp && ki >= 0.0f && ki <= maximum[loop].ki &&
           kd >= 0.0f && kd <= maximum[loop].kd;
}

int DjiMotor_Init(DjiMotorAddress_t address, DjiMotorModel_e model,
                  DjiMotorDriveMode_e drive, const DjiMotorConfig_t *config)
{
    Motor *motor;
    CanGroup *group;
    const DjiMotorPowerModel_t *power;
    int max_raw;
    uint16_t command_id;
    if (address.bus >= CAN_BUS_COUNT || (unsigned)address.group > DJI_MOTOR_GM ||
        address.slot >= DJI_MOTOR_SLOT_COUNT || !config ||
        (unsigned)model > DJI_MOTOR_M2006_C610 || (unsigned)drive > DJI_MOTOR_DRIVE_CURRENT ||
        (address.group == DJI_MOTOR_GM) != (model == DJI_MOTOR_GM6020) ||
        (address.group == DJI_MOTOR_M && drive != DJI_MOTOR_DRIVE_CURRENT))
        return 0;

    command_id = address.group == DJI_MOTOR_M ? 0x200u :
                 drive == DJI_MOTOR_DRIVE_CURRENT ? 0x1FEu : 0x1FFu;
    max_raw = model == DJI_MOTOR_M2006_C610 ? 10000 :
              drive == DJI_MOTOR_DRIVE_VOLTAGE ? DJI_MOTOR_GM6020_VOLTAGE_MAX_RAW : 16384;
    group = &s_groups[address.bus][address.group];
    motor = &group->slot[address.slot];
    if (motor->config.max_command_raw ||
        (group->command_id && group->command_id != command_id) ||
        (config->direction != -1 && config->direction != 1) ||
        (unsigned)config->control_side > DJI_MOTOR_SHAFT_SIDE ||
        (unsigned)config->position_feedback > DJI_MOTOR_POSITION_SINGLE_TURN ||
        !isfinite(config->gear_ratio) || config->gear_ratio < 0.0f || !isfinite(config->shaft_zero_rad) ||
        (config->control_side == DJI_MOTOR_SHAFT_SIDE &&
         (config->gear_ratio == 0.0f || config->position_feedback == DJI_MOTOR_POSITION_SINGLE_TURN)) ||
        !isfinite(config->max_speed_rad_s) || config->max_speed_rad_s <= 0.0f ||
        !isfinite(config->max_position_rad) || config->max_position_rad <= 0.0f ||
        !(config->position_speed_limit_rad_s > 0.0f &&
          config->position_speed_limit_rad_s <= config->max_speed_rad_s) ||
        config->max_command_raw <= 0 || config->max_command_raw > max_raw ||
        !PidValid(DJI_MOTOR_SPEED_PID, config->speed_pid.kp, config->speed_pid.ki, config->speed_pid.kd) ||
        !PidValid(DJI_MOTOR_POSITION_PID, config->position_pid.kp, config->position_pid.ki, config->position_pid.kd))
        return 0;

    power = config->power_model ? config->power_model : &s_models[model];
    if (config->power_limit_enabled &&
        (!(power->command_to_input > 0.0f) || !isfinite(power->command_to_input) ||
         !isfinite(power->c0) || !isfinite(power->c1) || !isfinite(power->c2) ||
         !isfinite(power->c3) || !isfinite(power->c4) || power->c4 < 0.0f || !isfinite(power->c5)))
        return 0;
    motor->config = *config;
    motor->model = model;
    motor->control.speed_pid = config->speed_pid;
    motor->control.position_pid = config->position_pid;
    motor->config.power_model = power;
    group->command_id = command_id;
    return 1;
}

static void ResetOutput(Motor *motor, uint8_t online)
{
    motor->speed = (PidHistory){0};
    motor->position = (PidHistory){0};
    taskENTER_CRITICAL();
    motor->output = (DjiMotorOutputData_t){.online = online};
    taskEXIT_CRITICAL();
}

static float Pid(const DjiMotorPidConfig_t *gain, PidHistory *history, float target,
                 float measured, float dt, float limit, int circular, float feedforward)
{
    float error = Difference(target - measured, circular);
    float derivative = history->have_previous && dt > 0.0f && gain->kd != 0.0f ?
                       Difference(measured - history->previous, circular) / dt : 0.0f;
    float output;
    if (gain->ki == 0.0f) history->integral = 0.0f;
    output = gain->kp * error + history->integral - gain->kd * derivative + feedforward;
    if (!isfinite(output))
    {
        *history = (PidHistory){0};
        return 0.0f;
    }
    history->previous = measured;
    history->have_previous = 1u;
    if (gain->ki != 0.0f && ((output >= -limit && output <= limit) ||
        (output > limit && error < 0.0f) || (output < -limit && error > 0.0f)))
        history->integral = Clamp(history->integral + gain->ki * error * dt, limit);
    return Clamp(output, limit);
}

static void Calculate(Motor *motor, uint32_t dt_us, float feedforward)
{
    const DjiMotorConfig_t *config = &motor->config;
    const DjiMotorStateData_t *state = &motor->state;
    const DjiMotorControlData_t *control = &motor->control;
    DjiMotorOutputData_t output = {0};
    float effort = control->target_effort;
    int shaft = config->control_side == DJI_MOTOR_SHAFT_SIDE;
    int single = config->position_feedback == DJI_MOTOR_POSITION_SINGLE_TURN;
    if (control->mode == DJI_MOTOR_STOP) return;
    if (control->mode != DJI_MOTOR_EFFORT)
    {
        float dt = dt_us * 1e-6f;
        float velocity = shaft ? state->shaft_speed_rad_s : state->motor_speed_rad_s;
        float angle = single ? state->motor_single_turn_rad :
                      shaft ? state->shaft_position_rad : state->motor_position_rad;
        output.speed_reference_rad_s = control->mode == DJI_MOTOR_SPEED ? control->target_speed_rad_s :
            Pid(&control->position_pid, &motor->position, control->target_position_rad,
                angle, dt, config->position_speed_limit_rad_s, single, 0.0f);
        effort = Pid(&control->speed_pid, &motor->speed, output.speed_reference_rad_s,
                     velocity, dt, 1.0f, 0, feedforward);
    }
    output.timestamp_us = SystemTimebase_NowUs();
    output.online = 1u;
    output.effort_before_power_limit = output.effort_after_power_limit = effort;
    output.command_before_power_limit_raw = output.command_after_power_limit_raw =
        (int16_t)(effort * config->max_command_raw * (shaft ? config->direction : 1));
    taskENTER_CRITICAL();
    motor->output = output;
    taskEXIT_CRITICAL();
}

static uint16_t GetU16(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
}

int DjiMotor_UpdateFeedback(DjiMotorAddress_t address)
{
    Motor *motor = FindMotor(address);
    CanFrame_t frame;
    DjiMotorStateData_t state;
    uint32_t now;
    int online, received, reconnect;
    uint16_t encoder = 0u;
    if (!motor) return 0;

    received = Can_ReadLatest(address.bus,
        (uint16_t)(0x201u + address.slot + (address.group == DJI_MOTOR_GM ? 4u : 0u)), &frame);
    if (received && frame.dlc == 8u) encoder = GetU16(frame.data);
    else received = 0;
    now = SystemTimebase_NowUs();
    state = motor->state;
    online = motor->output.online &&
             (uint32_t)(now - state.rx_timestamp_us) < DJI_MOTOR_FEEDBACK_TIMEOUT_US;
    /* 超时后同一缓存帧不能在计时器回绕时恢复输出。 */
    if (!received || encoder >= COUNTS_PER_TURN ||
        (motor->have_feedback && !motor->output.online && frame.sequence == motor->feedback_sequence) ||
        (uint32_t)(now - frame.rx_timestamp_us) >= DJI_MOTOR_FEEDBACK_TIMEOUT_US)
    {
        if (!online && motor->output.online) ResetOutput(motor, 0u);
        return online;
    }

    reconnect = motor->have_feedback && (!motor->output.online ||
        (uint32_t)(frame.rx_timestamp_us - state.rx_timestamp_us) >= DJI_MOTOR_FEEDBACK_TIMEOUT_US);
    if (motor->have_feedback && !reconnect)
    {
        int delta = (int)encoder - state.encoder_counts;
        if (delta > COUNTS_PER_TURN / 2) delta -= COUNTS_PER_TURN;
        if (delta < -COUNTS_PER_TURN / 2) delta += COUNTS_PER_TURN;
        state.motor_position_counts += delta;
    }
    /* A long gap re-anchors the encoder without guessing motion or redefining zero. */
    if (reconnect) ResetOutput(motor, 0u);
    motor->feedback_sequence = frame.sequence;
    state.rx_timestamp_us = frame.rx_timestamp_us;
    ++state.feedback_reads;
    state.encoder_counts = encoder;
    state.current_raw = (int16_t)GetU16(frame.data + 4);
    state.motor_position_rad = (float)state.motor_position_counts * RAD_PER_COUNT;
    state.motor_single_turn_rad = encoder * RAD_PER_COUNT;
    state.speed_rpm_raw = (int16_t)GetU16(frame.data + 2);
    state.motor_speed_rad_s = state.speed_rpm_raw * 0.10471975512f;
    if (motor->model != DJI_MOTOR_M2006_C610)
    {
        state.temperature_c = frame.data[6];
        state.valid_mask |= DJI_MOTOR_STATE_VALID_TEMPERATURE;
    }
    if (motor->config.gear_ratio > 0.0f)
    {
        float ratio = motor->config.direction / motor->config.gear_ratio;
        state.shaft_position_rad = state.motor_position_rad * ratio - motor->config.shaft_zero_rad;
        state.shaft_speed_rad_s = state.motor_speed_rad_s * ratio;
        state.valid_mask |= DJI_MOTOR_STATE_VALID_SHAFT;
    }
    taskENTER_CRITICAL();
    motor->state = state;
    motor->output.online = 1u;
    motor->have_feedback = 1u;
    taskEXIT_CRITICAL();
    /* Restore the retained target with no elapsed integration; the next setter uses real dt. */
    if (!online || reconnect)
        Calculate(motor, 0u, 0.0f);
    return 1;
}

static int SetTarget(Motor *motor, DjiMotorMode_e mode, float target, uint32_t dt_us, float feedforward)
{
    taskENTER_CRITICAL();
    motor->control.mode = mode;
    motor->control.target_speed_rad_s = mode == DJI_MOTOR_SPEED ? target : 0.0f;
    motor->control.target_position_rad = mode == DJI_MOTOR_POSITION ? target : 0.0f;
    motor->control.target_effort = mode == DJI_MOTOR_EFFORT ? target : 0.0f;
    taskEXIT_CRITICAL();
    if (motor->output.online) Calculate(motor, dt_us, feedforward);
    return 1;
}

int DjiMotor_SetPidSpeed(DjiMotorAddress_t address, float speed_rad_s, uint32_t dt_us)
{
    Motor *motor = FindMotor(address);
    return motor && fabsf(speed_rad_s) <= motor->config.max_speed_rad_s &&
           SetTarget(motor, DJI_MOTOR_SPEED, speed_rad_s, dt_us, 0.0f);
}

int DjiMotor_SetPidPosition(DjiMotorAddress_t address, float position_rad, uint32_t dt_us)
{
    return DjiMotor_SetPidPositionWithFeedforward(address, position_rad, dt_us, 0.0f);
}

int DjiMotor_SetPidPositionWithFeedforward(DjiMotorAddress_t address, float position_rad,
                                         uint32_t dt_us, float feedforward)
{
    Motor *motor = FindMotor(address);
    return motor && fabsf(feedforward) <= 1.0f && fabsf(position_rad) <= motor->config.max_position_rad &&
           (motor->config.position_feedback != DJI_MOTOR_POSITION_SINGLE_TURN ||
            (position_rad >= 0.0f && position_rad < TWO_PI)) &&
           SetTarget(motor, DJI_MOTOR_POSITION, position_rad, dt_us, feedforward);
}

int DjiMotor_SetEffort(DjiMotorAddress_t address, float effort)
{
    Motor *motor = FindMotor(address);
    return motor && fabsf(effort) <= 1.0f && SetTarget(motor, DJI_MOTOR_EFFORT, effort, 0u, 0.0f);
}

int DjiMotor_SetPid(DjiMotorAddress_t address, DjiMotorPidLoop_e loop, float kp, float ki, float kd)
{
    Motor *motor = FindMotor(address);
    DjiMotorPidConfig_t *gain;
    if (!motor || !PidValid(loop, kp, ki, kd))
        return 0;
    gain = loop == DJI_MOTOR_SPEED_PID ? &motor->control.speed_pid : &motor->control.position_pid;
    taskENTER_CRITICAL();
    *gain = (DjiMotorPidConfig_t){kp, ki, kd};
    taskEXIT_CRITICAL();
    return 1;
}

void DjiMotor_Stop(DjiMotorAddress_t address)
{
    Motor *motor = FindMotor(address);
    if (!motor) return;
    taskENTER_CRITICAL();
    motor->control.mode = DJI_MOTOR_STOP;
    motor->control.target_speed_rad_s = 0.0f;
    motor->control.target_position_rad = 0.0f;
    motor->control.target_effort = 0.0f;
    taskEXIT_CRITICAL();
    ResetOutput(motor, motor->output.online);
}

int DjiMotor_SetPowerLimit(float watts)
{
    if (!isfinite(watts) || watts < 0.0f) return 0;
    s_power_limit = watts;
    return 1;
}

/* Total model power at scale k is (a*k + b)*k + c. Use the right endpoint. */
static float PowerScale(void)
{
    float a = 0.0f, b = 0.0f, c = -s_power_limit, d, root;
    unsigned bus, group, slot;
    if (s_power_limit == 0.0f) return 1.0f;
    for (bus = 0u; bus < CAN_BUS_COUNT; ++bus)
        for (group = 0u; group < 2u; ++group)
            for (slot = 0u; slot < DJI_MOTOR_SLOT_COUNT; ++slot)
            {
                const Motor *motor = &s_groups[bus][group].slot[slot];
                const DjiMotorPowerModel_t *model = motor->config.power_model;
                float x, w;
                if (!motor->config.power_limit_enabled) continue;
                x = motor->output.command_before_power_limit_raw * model->command_to_input;
                w = motor->output.online ? motor->state.motor_speed_rad_s : 0.0f;
                a += model->c4 * x * x;
                b += model->c1 * x + model->c3 * x * w;
                c += model->c0 + model->c2 * w + model->c5 * w * w;
            }
    if (a + b + c <= 0.0f) return 1.0f;
    if (a == 0.0f) return b > 0.0f && c <= 0.0f ? -c / b : 0.0f;
    d = b*b - 4.0f*a*c;
    if (!(d >= 0.0f) || !isfinite(d)) return 0.0f;
    root = b > 0.0f && c < 0.0f ? -2.0f*c / (b + sqrtf(d)) : (-b + sqrtf(d)) / (2.0f*a);
    return root >= 0.0f && root <= 1.0f ? root : 0.0f;
}

int DjiMotor_Submit(int output_enabled, DjiMotorPowerResult_t *power_out)
{
    unsigned bus, group, slot;
    int accepted = 1;
    float scale = output_enabled ? PowerScale() : 0.0f;
    DjiMotorPowerResult_t result = {.scale = scale, .valid = 1u, .feasible = 1u};
    for (bus = 0u; bus < CAN_BUS_COUNT; ++bus)
        for (group = 0u; group < 2u; ++group)
        {
            CanGroup *frames = &s_groups[bus][group];
            uint8_t data[8];
            if (!frames->command_id) continue;
            for (slot = 0u; slot < DJI_MOTOR_SLOT_COUNT; ++slot)
            {
                Motor *motor = &frames->slot[slot];
                float k = motor->config.power_limit_enabled ? scale : (float)(output_enabled != 0);
                int16_t command = (int16_t)(motor->output.command_before_power_limit_raw * k);
                if (power_out && motor->config.power_limit_enabled)
                {
                    const DjiMotorPowerModel_t *model = motor->config.power_model;
                    float x = motor->output.command_before_power_limit_raw * model->command_to_input;
                    float y = command * model->command_to_input;
                    float w = motor->output.online ? motor->state.motor_speed_rad_s : 0.0f;
                    float constant = model->c0 + model->c2*w + model->c5*w*w;
                    result.requested_w += model->c4*x*x + (model->c1 + model->c3*w)*x + constant;
                    result.applied_w += model->c4*y*y + (model->c1 + model->c3*w)*y + constant;
                    result.online_count += motor->output.online;
                    result.valid &= motor->output.online;
                }
                taskENTER_CRITICAL();
                motor->output.command_after_power_limit_raw = command;
                motor->output.effort_after_power_limit = motor->output.effort_before_power_limit * k;
                taskEXIT_CRITICAL();
                data[2u*slot] = (uint8_t)((uint16_t)command >> 8);
                data[2u*slot + 1u] = (uint8_t)command;
            }
            if (!Can_SubmitTx((uint8_t)bus, frames->command_id, data, sizeof(data))) accepted = 0;
        }
    if (power_out)
    {
        result.feasible = s_power_limit == 0.0f || result.applied_w <= s_power_limit + 0.001f;
        *power_out = result;
    }
    return accepted;
}

int DjiMotor_GetState(DjiMotorAddress_t address, DjiMotorStateData_t *out)
{
    Motor *motor = FindMotor(address);
    int success;
    if (!motor || !out) return 0;
    taskENTER_CRITICAL();
    success = motor->have_feedback;
    if (success) *out = motor->state;
    taskEXIT_CRITICAL();
    return success;
}

int DjiMotor_GetControl(DjiMotorAddress_t address, DjiMotorControlData_t *out)
{
    Motor *motor = FindMotor(address);
    if (!motor || !out) return 0;
    taskENTER_CRITICAL();
    *out = motor->control;
    taskEXIT_CRITICAL();
    return 1;
}

int DjiMotor_GetOutput(DjiMotorAddress_t address, DjiMotorOutputData_t *out)
{
    Motor *motor = FindMotor(address);
    if (!motor || !out) return 0;
    taskENTER_CRITICAL();
    *out = motor->output;
    taskEXIT_CRITICAL();
    return 1;
}
