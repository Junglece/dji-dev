/* 单电机初始化、活动请求、控制计算及只读副本接口。 */
#include "dji_motor.h"

#include "validate_dji_motor.h"
#include "system_timebase_1mhz.h"
#include "task.h"
#include <math.h>
#include <string.h>

#define DJI_TWO_PI      6.28318530718f

/* 应用本拍活动增益，不改变已有积分和微分历史。 */
static void ApplyPidConfig(DjiMotorPid_t *pid, const DjiMotorPidConfig_t *config)
{
    pid->kp = config->kp;
    pid->ki = config->ki;
    pid->kd = config->kd;
    pid->derivative_tau_s = config->derivative_tau_s;
}

/* 调度器前初始化实例及两环；Control/Output初始可读，State等待首帧。 */
int DjiMotor_Init(DjiMotor_t *motor, const DjiMotorConfig_t *config)
{
    DjiMotorControlData_t control = {DJI_MOTOR_STOP};
    uint16_t rx_id, tx_id;
    uint8_t slot;
    int16_t limit;
    if (!motor || !config ||
        !DjiMotorTransport_GetCanAddress(config->model, config->esc_id, config->drive_mode,
                                     &rx_id, &tx_id, &slot, &limit) ||
        !DjiMotorValidate_IsConfigValid(config, limit))
        return 0;
    memset(motor, 0, sizeof(*motor));
    motor->private_config = *config;
    motor->private_rx_id = rx_id;
    motor->private_tx_id = tx_id;
    motor->private_command_slot = slot;
    motor->private_control_queue = xQueueCreateStatic(1u, sizeof(control),
        motor->private_control_storage, &motor->private_control_queue_buffer);
    motor->private_state_queue = xQueueCreateStatic(1u, sizeof(DjiMotorStateData_t),
        motor->private_state_storage, &motor->private_state_queue_buffer);
    motor->private_output_queue = xQueueCreateStatic(1u, sizeof(DjiMotorOutputData_t),
        motor->private_output_storage, &motor->private_output_queue_buffer);
    if (!motor->private_control_queue || !motor->private_state_queue || !motor->private_output_queue)
        return 0;
    DjiMotorPid_Init(&motor->private_speed_pid, config->speed_pid.kp, config->speed_pid.ki,
                    config->speed_pid.kd, -1.0f, 1.0f);
    DjiMotorPid_Init(&motor->private_position_pid, config->position_pid.kp, config->position_pid.ki,
                    config->position_pid.kd, -config->position_speed_limit_rad_s,
                    config->position_speed_limit_rad_s);
    motor->private_position_pid.input_period =
        config->position_feedback == DJI_MOTOR_POSITION_SINGLE_TURN ? DJI_TWO_PI : 0.0f;
    motor->private_speed_pid.derivative_tau_s = config->speed_pid.derivative_tau_s;
    motor->private_position_pid.derivative_tau_s = config->position_pid.derivative_tau_s;
    control.speed_pid = config->speed_pid;
    control.position_pid = config->position_pid;
    (void)xQueueOverwrite(motor->private_control_queue, &control);
    (void)xQueueOverwrite(motor->private_output_queue, &motor->private_output);
    motor->private_initialized = 1u;
    return 1;
}

/* 校验后原子更新模式和全部目标；队列是唯一活动请求，保留PID参数。 */
int DjiMotor_SetRequest(DjiMotor_t *motor, const DjiMotorRequest_t *request)
{
    DjiMotorControlData_t control;
    if (!motor || !motor->private_initialized ||
        !DjiMotorValidate_IsRequestValid(&motor->private_config, request))
        return 0;
    taskENTER_CRITICAL();
    (void)xQueuePeek(motor->private_control_queue, &control, 0u);
    control.mode = request->mode;
    control.target_speed_rad_s = request->speed_rad_s;
    control.target_position_rad = request->position_rad;
    control.target_effort = request->effort;
    (void)xQueueOverwrite(motor->private_control_queue, &control);
    taskEXIT_CRITICAL();
    return 1;
}
/* 提交速度单环目标，rad/s。 */
int DjiMotor_SetSpeed(DjiMotor_t *motor, float speed_rad_s)
{
    DjiMotorRequest_t request = {DJI_MOTOR_SPEED, speed_rad_s, 0.0f, 0.0f};
    return DjiMotor_SetRequest(motor, &request);
}
/* 提交位置串级目标，rad，参考方式由配置决定。 */
int DjiMotor_SetPosition(DjiMotor_t *motor, float position_rad)
{
    DjiMotorRequest_t request = {DJI_MOTOR_POSITION, 0.0f, position_rad, 0.0f};
    return DjiMotor_SetRequest(motor, &request);
}
/* 提交归一化直接输出，不运行电机PID。 */
int DjiMotor_SetEffort(DjiMotor_t *motor, float effort)
{
    DjiMotorRequest_t request = {DJI_MOTOR_EFFORT, 0.0f, 0.0f, effort};
    return DjiMotor_SetRequest(motor, &request);
}
/* 只把模式置STOP，目标与增益保留到下次请求。 */
void DjiMotor_Stop(DjiMotor_t *motor)
{
    DjiMotorControlData_t control;
    if (!motor || !motor->private_initialized) return;
    taskENTER_CRITICAL();
    (void)xQueuePeek(motor->private_control_queue, &control, 0u);
    control.mode = DJI_MOTOR_STOP;
    (void)xQueueOverwrite(motor->private_control_queue, &control);
    taskEXIT_CRITICAL();
}
/* 原子修改一组活动增益；计算任务下拍应用，不自动清历史。 */
int DjiMotor_SetPid(DjiMotor_t *motor, DjiMotorPidLoop_e loop, const DjiMotorPidConfig_t *config)
{
    DjiMotorControlData_t control;
    if (!motor || !motor->private_initialized || !DjiMotorValidate_IsPidValid(config, loop))
        return 0;
    taskENTER_CRITICAL();
    (void)xQueuePeek(motor->private_control_queue, &control, 0u);
    if (loop == DJI_MOTOR_SPEED_PID) control.speed_pid = *config;
    else control.position_pid = *config;
    (void)xQueueOverwrite(motor->private_control_queue, &control);
    taskEXIT_CRITICAL();
    return 1;
}

/* 实测dt下执行单台编码器闭环或直接输出；不持有上层IMU/PID。 */
void DjiMotor_ControlStep(DjiMotor_t *motor, uint32_t now_us, uint32_t dt_us, int output_enabled)
{
    DjiMotorControlData_t control;
    const DjiMotorStateData_t *state;
    DjiMotorOutputData_t *output;
    float measured_speed, measured_position, dt_s, effort;
    if (!DjiMotor_GetControl(motor, &control)) return;
    state = &motor->private_feedback_state;
    output = &motor->private_output;
    ApplyPidConfig(&motor->private_speed_pid, &control.speed_pid);
    ApplyPidConfig(&motor->private_position_pid, &control.position_pid);
    memset(output, 0, sizeof(*output));
    output->timestamp_us = now_us;
    output->online = (uint8_t)(motor->private_have_encoder &&
        (uint32_t)(SystemTimebase_NowUs() - state->rx_timestamp_us) < DJI_MOTOR_FEEDBACK_TIMEOUT_US);
    if (!output->online || !output_enabled || control.mode == DJI_MOTOR_STOP || dt_us == 0u)
    {
        DjiMotorPid_Reset(&motor->private_speed_pid);
        DjiMotorPid_Reset(&motor->private_position_pid);
        (void)xQueueOverwrite(motor->private_output_queue, output);
        return;
    }
    dt_s = (float)dt_us * 0.000001f;
    measured_speed = motor->private_config.control_side == DJI_MOTOR_SHAFT_SIDE ?
        state->shaft_speed_rad_s : state->motor_speed_rad_s;
    measured_position = motor->private_config.control_side == DJI_MOTOR_SHAFT_SIDE ?
        state->shaft_position_rad : state->motor_position_rad;
    if (motor->private_config.position_feedback == DJI_MOTOR_POSITION_SINGLE_TURN)
        measured_position = state->motor_single_turn_rad;
    if (control.mode == DJI_MOTOR_EFFORT) effort = control.target_effort;
    else
    {
        output->speed_reference_rad_s = control.mode == DJI_MOTOR_POSITION ?
            DjiMotorPid_Step(&motor->private_position_pid, control.target_position_rad, measured_position, dt_s) :
            control.target_speed_rad_s;
        effort = DjiMotorPid_Step(&motor->private_speed_pid, output->speed_reference_rad_s, measured_speed, dt_s);
    }
    if (!isfinite(effort))
    {
        effort = 0.0f;
        DjiMotorPid_Reset(&motor->private_speed_pid);
        DjiMotorPid_Reset(&motor->private_position_pid);
    }
    /* PID自身限幅；直接输出已由SetRequest限制在-1..1。 */
    output->effort_before_power_limit = output->effort_after_power_limit = effort;
    output->command_before_power_limit_raw = output->command_after_power_limit_raw =
        (int16_t)(output->effort_before_power_limit * motor->private_config.max_command_raw *
            (motor->private_config.control_side == DJI_MOTOR_SHAFT_SIDE ? motor->private_config.direction : 1));
    (void)xQueueOverwrite(motor->private_output_queue, output);
}

/* 复制唯一活动请求，不执行控制。 */
int DjiMotor_GetControl(DjiMotor_t *motor, DjiMotorControlData_t *out)
{
    return motor && motor->private_initialized && out && xQueuePeek(motor->private_control_queue, out, 0u) == pdTRUE;
}
/* 复制已解析反馈，首次发布前失败。 */
int DjiMotor_GetState(DjiMotor_t *motor, DjiMotorStateData_t *out)
{
    return motor && motor->private_initialized && out && xQueuePeek(motor->private_state_queue, out, 0u) == pdTRUE;
}
/* 复制最终输出，不代表CAN已发送。 */
int DjiMotor_GetOutput(DjiMotor_t *motor, DjiMotorOutputData_t *out)
{
    return motor && motor->private_initialized && out && xQueuePeek(motor->private_output_queue, out, 0u) == pdTRUE;
}
