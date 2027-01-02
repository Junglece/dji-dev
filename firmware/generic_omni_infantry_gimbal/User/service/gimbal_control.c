/* 云台两轴控制：Yaw惯性双环、Pitch编码器串级；不解释原始遥控或计算底盘命令。 */
#include "gimbal_control.h"
#include "system_timebase_1mhz.h"
#include "operator_command.h"
#include "robot_kinematics.h"
#include "robot_link.h"
#include "device/bmi088/bmi088.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

#define YAW_TWO_PI 6.28318530718f
/* 重力前馈归一化至±25000电压指令，角度从机械水平起算，正向沿编码器。 */
#define PITCH_GRAVITY_FF_OFFSET 0.0428297879552f
#define PITCH_GRAVITY_FF_SINE   0.112938287104f

/* ===== 装机配置 ===== */
/* 上档与中档共用惯性串级参数。位置环输出角速度目标（rad/s）。
 * 速度环输出归一化电压请求，±1 对应 GM6020 CAN 电压指令 ±25000。
 * 微分取实测值，积分仅在未饱和或误差能使输出脱离饱和时累加。 */
const GimbalPidConfig_t YAW_SPEED_PID_CONFIG = {0.1f, 0.5f, 0.0f, 0.0f};
const GimbalPidConfig_t YAW_POSITION_PID_CONFIG = {100.0f, 30.0f, 5.0f, 0.0f};

/* yaw设备只接受APP双环算出的effort，不再运行编码器PID。 */
const DjiMotorConfig_t YAW_MOTOR_CONFIG = {
    .control_side = DJI_MOTOR_SHAFT_SIDE,
    .direction = 1, .gear_ratio = 1.0f, .shaft_zero_rad = 0.0f,
    .max_speed_rad_s = YAW_MAX_SPEED_RAD_S, .max_position_rad = 1000.0f,
    .position_speed_limit_rad_s = YAW_MAX_SPEED_RAD_S,
    .max_command_raw = DJI_MOTOR_GM6020_VOLTAGE_MAX_RAW
};

/* pitch绑定CAN2 GM6020 ID2；单圈绝对位置环串编码器速度环。实际增益以本配置及RAM目录为准。 */
const DjiMotorConfig_t PITCH_MOTOR_CONFIG = {
    .control_side = DJI_MOTOR_ROTOR_SIDE,
    .position_feedback = DJI_MOTOR_POSITION_SINGLE_TURN,
    .direction = 1, .gear_ratio = 1.0f, .shaft_zero_rad = 0.0f,
    .max_speed_rad_s = PITCH_MAX_SPEED_RAD_S, .max_position_rad = 6.28318530718f,
    .position_speed_limit_rad_s = PITCH_MAX_SPEED_RAD_S,
    .max_command_raw = DJI_MOTOR_GM6020_VOLTAGE_MAX_RAW,
    .speed_pid = {.kp = 0.0196608f, .ki = 0.0f, .kd = 0.0f},
    .position_pid = {.kp = 400.0f, .ki = 0.0f, .kd = 0.0f}
};

/* ===== 运行状态 ===== */
typedef struct
{
    float integral; /* 已乘Ki的积分输出项，不是原始误差积分。 */
    float prev_measured, filtered_derivative;
    uint8_t have_prev;
} GimbalPidState_t;

typedef struct
{
    DjiMotorAddress_t motor;
    GimbalYawControl_t control; /* 目标、速度参考与活动PID参数。 */
    GimbalPidState_t speed_history, position_history;
    uint8_t running, online;
} GimbalYawState_t;

typedef struct
{
    DjiMotorAddress_t motor;
    float target_signed_rad; /* 行程内-30..10度，避免跨0限位跳变。 */
    float gravity_ff_scale, gravity_ff_effort;
    uint8_t tracking, online;
} GimbalPitchState_t;

GimbalYawState_t g_gimbal_yaw = {.motor = {0u, DJI_MOTOR_GM, 0u}}; /* CAN1，电调1 */
GimbalPitchState_t g_gimbal_pitch = {
    .motor = {1u, DJI_MOTOR_GM, 1u}, .gravity_ff_scale = PITCH_GRAVITY_FF_DEFAULT_SCALE
}; /* CAN2，电调2 */
static int s_gimbal_initialized;
static uint8_t s_gimbal_aim_active; /* 本拍两轴目标来自小电脑绝对目标，不是遥控积分。 */

/* ===== 圆周角度与 PID ===== */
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
static int GimbalPid_IsConfigValid(const GimbalPidConfig_t *config, GimbalPidLoop_e loop)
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
static void GimbalPid_Reset(GimbalPidState_t *pid)
{
    memset(pid, 0, sizeof(*pid));
}

/* 按测量微分、条件积分和对称限幅计算，不在参数变化时重置历史。 */
static float GimbalPid_Step(GimbalPidState_t *pid, const GimbalPidConfig_t *config, float target,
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

/* 归一化圆周角，目标跨0与反馈跨正负pi时仍走最短误差。 */
static float GimbalControl_WrapAngle(float angle)
{
    angle = fmodf(angle, YAW_TWO_PI);
    return angle < 0.0f ? angle + YAW_TWO_PI : angle;
}

/* 折算到 [-π, π]，恰好半圈时保留原差值的符号。 */
static float GimbalControl_WrapSigned(float angle)
{
    angle = fmodf(angle, YAW_TWO_PI);
    if (angle > 3.14159265359f) angle -= YAW_TWO_PI;
    if (angle < -3.14159265359f) angle += YAW_TWO_PI;
    return angle;
}

/* ===== 单轴控制 ===== */

/* Yaw 位置环和速度环均使用惯性反馈。 */
static void YawControl_Step(GimbalYawControl_t *control, float position_rad, float speed_rad_s,
                            uint32_t dt_us, int running)
{
    float pid_output = 0.0f;
    int enabled = running && dt_us != 0u;
    control->speed_reference_rad_s = 0.0f;
    if (enabled)
    {
        float dt_s = (float)dt_us * 0.000001f;
        control->speed_reference_rad_s = GimbalPid_Step(&g_gimbal_yaw.position_history, &control->position_pid,
            control->heading_target_rad, position_rad, dt_s, YAW_MAX_SPEED_RAD_S, YAW_TWO_PI);
        pid_output = GimbalPid_Step(&g_gimbal_yaw.speed_history, &control->speed_pid, control->speed_reference_rad_s,
            speed_rad_s, dt_s, 1.0f, 0.0f);
    }
    if (!enabled || !isfinite(pid_output))
    {
        GimbalPid_Reset(&g_gimbal_yaw.speed_history);
        GimbalPid_Reset(&g_gimbal_yaw.position_history);
        pid_output = 0.0f;
    }
    if (enabled)
        (void)DjiMotor_SetEffort(g_gimbal_yaw.motor, pid_output);
    else
        DjiMotor_Stop(g_gimbal_yaw.motor);
}

/* 按单圈编码器的有符号角限位，跨过编码器零点时仍保持行程连续。 */
static float PitchControl_LimitTarget(float angle)
{
    if (angle < PITCH_HIGHEST_RAD) return PITCH_HIGHEST_RAD;
    if (angle > PITCH_LOWEST_RAD) return PITCH_LOWEST_RAD;
    return angle;
}

/* 右竖杆改变位置目标的速度，回中保持；首次运行从当前绝对角开始。
 * 视觉仰角与姿态回传共用ROBOT_PITCH_HORIZONTAL_RAD/ROBOT_PITCH_DIRECTION水平参考，
 * 先换算成编码器有符号角再限行程。 */
static float PitchControl_Step(const OperatorCommand_t *input, int aiming, float aim_pitch_rad,
                               uint32_t dt_us, int output_enabled)
{
    DjiMotorStateData_t state;
    float feedforward = 0.0f;
    int running = output_enabled && input &&
                  (input->mode != OPERATOR_STOP) &&
                  GimbalControl_GetPitchState(&state);
    if (running)
    {
        float absolute_target;
        if (aiming)
        {
            /* 与RobotKinematics的回传互逆：编码器角 = 水平参考 + 方向 * 机械仰角。 */
            g_gimbal_pitch.target_signed_rad = PitchControl_LimitTarget(
                GimbalControl_WrapSigned(ROBOT_PITCH_HORIZONTAL_RAD +
                                         ROBOT_PITCH_DIRECTION * aim_pitch_rad));
            g_gimbal_pitch.tracking = 1u; /* 退出自瞄后从该目标继续，不回落到实测角。 */
        }
        else
        {
            if (!g_gimbal_pitch.tracking)
            {
                float angle = state.motor_single_turn_rad;
                if (angle > 3.14159265359f) angle -= 6.28318530718f;
                g_gimbal_pitch.target_signed_rad = PitchControl_LimitTarget(angle);
                g_gimbal_pitch.tracking = 1u;
            }
            g_gimbal_pitch.target_signed_rad = PitchControl_LimitTarget(g_gimbal_pitch.target_signed_rad + input->pitch_rate_rad_s * ((float)dt_us * 1e-6f));
        }
        absolute_target = g_gimbal_pitch.target_signed_rad < 0.0f ? g_gimbal_pitch.target_signed_rad + 6.28318530718f : g_gimbal_pitch.target_signed_rad;
        if (!aiming && input->mode == OPERATOR_FREE && dt_us != 0u)
        {
            float scale, angle = GimbalControl_WrapSigned(state.motor_single_turn_rad);
            taskENTER_CRITICAL();
            scale = g_gimbal_pitch.gravity_ff_scale;
            taskEXIT_CRITICAL();
            if (scale > 0.0f && angle >= PITCH_HIGHEST_RAD && angle <= PITCH_LOWEST_RAD)
            {
                feedforward = scale * (PITCH_GRAVITY_FF_OFFSET + PITCH_GRAVITY_FF_SINE *
                    sinf(state.motor_single_turn_rad - ROBOT_PITCH_HORIZONTAL_RAD));
            }
        }
        if (!DjiMotor_SetPidPositionWithFeedforward(g_gimbal_pitch.motor, absolute_target, dt_us, feedforward))
            feedforward = 0.0f;
    }
    else
    {
        g_gimbal_pitch.tracking = 0u;
        DjiMotor_Stop(g_gimbal_pitch.motor);
    }
    return feedforward;
}

/* ===== 周期输入 ===== */

/* 只有有效且未过期的小电脑绝对目标才接管两轴；年龄按本拍时间计算，不续期。 */
static int GimbalControl_AimReady(uint32_t now_us, RobotLinkAutoAimTarget_t *target)
{
    static SampleAge_t age;
    return RobotLink_GetAutoAimTarget(target) && target->valid &&
           SampleAge_IsFresh(&age, target->rx_timestamp_us, now_us - target->rx_timestamp_us, GIMBAL_AIM_TIMEOUT_US) &&
           isfinite(target->yaw_rad) && isfinite(target->pitch_rad);
}

/* ===== 初始化与周期入口 ===== */
int GimbalControl_Init(void)
{
    g_gimbal_yaw.control.speed_pid = YAW_SPEED_PID_CONFIG;
    g_gimbal_yaw.control.position_pid = YAW_POSITION_PID_CONFIG;
    GimbalPid_Reset(&g_gimbal_yaw.speed_history);
    GimbalPid_Reset(&g_gimbal_yaw.position_history);
    s_gimbal_initialized = GimbalPid_IsConfigValid(&g_gimbal_yaw.control.speed_pid, GIMBAL_SPEED_PID) &&
                    GimbalPid_IsConfigValid(&g_gimbal_yaw.control.position_pid, GIMBAL_POSITION_PID) &&
                    DjiMotor_Init(g_gimbal_yaw.motor, DJI_MOTOR_GM6020, DJI_MOTOR_DRIVE_VOLTAGE, &YAW_MOTOR_CONFIG) &&
                    DjiMotor_Init(g_gimbal_pitch.motor, DJI_MOTOR_GM6020, DJI_MOTOR_DRIVE_VOLTAGE, &PITCH_MOTOR_CONFIG);
    return s_gimbal_initialized;
}

/* 两轴目标和PID仅在本模块推进；操作解释与底盘协调在各自模块完成。 */
void GimbalControl_Step(uint32_t now_us, uint32_t dt_us, int output_enabled)
{
    OperatorCommand_t input = {0};
    RobotLinkAutoAimTarget_t aim = {0};
    static SampleAge_t imu_age;
    ImuOutput_t imu;
    GimbalYawControl_t control;
    float measured_position = 0.0f, measured_speed = 0.0f, pitch_gravity_ff;
    int running, aiming;
    if (!s_gimbal_initialized) return; /* 初始化失败不控制，也不在周期内重试。 */
    (void)GimbalControl_GetYawControl(&control);
    g_gimbal_yaw.online = (uint8_t)DjiMotor_UpdateFeedback(g_gimbal_yaw.motor);
    g_gimbal_pitch.online = (uint8_t)DjiMotor_UpdateFeedback(g_gimbal_pitch.motor);
    (void)OperatorCommand_GetOutput(&input);
    /* STOP 期间仍判龄，恢复时不能使用已过期的采样。 */
    running = Bmi088_GetOutput(&imu) &&
        SampleAge_IsFresh(&imu_age, imu.timestamp_us, SystemTimebase_NowUs() - imu.timestamp_us, YAW_IMU_TIMEOUT_US) &&
        g_gimbal_yaw.online && input.mode != OPERATOR_STOP && output_enabled && (imu.attitude_flags & 1u) &&
        isfinite(imu.euler_rad[2]) &&
        isfinite(imu.gyro_body_rad_s[2]);
    aiming = GimbalControl_AimReady(now_us, &aim) && running;
    if (running)
    {
        measured_position = GimbalControl_WrapAngle(YAW_IMU_DIRECTION * imu.euler_rad[2]);
        measured_speed = YAW_IMU_DIRECTION * imu.gyro_body_rad_s[2];
        if (!g_gimbal_yaw.running)
        {
            control.heading_target_rad = measured_position; /* 无绝对目标时从当前朝向开始。 */
        }
        /* 小电脑目标是与0x300同坐标系的绝对航向，直接替换积分结果；失效时退回摇杆积分。 */
        if (aiming)
            control.heading_target_rad = GimbalControl_WrapAngle(aim.yaw_rad);
        else
            control.heading_target_rad = GimbalControl_WrapAngle(control.heading_target_rad +
                input.yaw_rate_rad_s * ((float)dt_us * 1e-6f));
        /* 限制目标相对实测航向的超前量，避免位置误差跨越±pi换号；受阻时不无限积累目标。 */
        {
            float lead = GimbalControl_WrapSigned(control.heading_target_rad - measured_position);
            if (lead > YAW_TARGET_LEAD_MAX_RAD)
                control.heading_target_rad = GimbalControl_WrapAngle(measured_position + YAW_TARGET_LEAD_MAX_RAD);
            else if (lead < -YAW_TARGET_LEAD_MAX_RAD)
                control.heading_target_rad = GimbalControl_WrapAngle(measured_position - YAW_TARGET_LEAD_MAX_RAD);
        }
    }

    YawControl_Step(&control, measured_position, measured_speed, dt_us, running);
    pitch_gravity_ff = PitchControl_Step(&input, aiming, aim.pitch_rad, dt_us, output_enabled);
    taskENTER_CRITICAL();
    g_gimbal_yaw.running = (uint8_t)running;
    s_gimbal_aim_active = (uint8_t)aiming;
    g_gimbal_yaw.control.heading_target_rad = control.heading_target_rad;
    g_gimbal_yaw.control.speed_reference_rad_s = control.speed_reference_rad_s;
    g_gimbal_yaw.control.imu_heading_rad = measured_position;
    g_gimbal_yaw.control.imu_speed_rad_s = measured_speed;
    g_gimbal_yaw.control.imu_timestamp_us = running ? imu.timestamp_us : 0u;
    g_gimbal_pitch.gravity_ff_effort = pitch_gravity_ff;
    taskEXIT_CRITICAL();
}

/* 只更新 RAM 中的前馈比例，越界或非有限值不改变原设置。 */
int GimbalControl_SetPitchGravityFeedforwardScale(float scale)
{
    if (!(scale >= 0.0f && scale <= PITCH_GRAVITY_FF_MAX_SCALE)) return 0;
    taskENTER_CRITICAL();
    g_gimbal_pitch.gravity_ff_scale = scale;
    taskEXIT_CRITICAL();
    return 1;
}

/* 一次复制当前配置和最近一拍的结果。调参后，新比例可能尚未参与控制计算。 */
void GimbalControl_GetPitchGravityFeedforward(float *scale, float *effort)
{
    taskENTER_CRITICAL();
    *scale = g_gimbal_pitch.gravity_ff_scale;
    *effort = g_gimbal_pitch.gravity_ff_effort;
    taskEXIT_CRITICAL();
}

/* ===== 状态读取 ===== */

/* 复制APP惯性目标、速度参考与活动增益，不读取电机的effort请求。 */
int GimbalControl_GetYawControl(GimbalYawControl_t *out)
{
    if (!s_gimbal_initialized || !out) return 0;
    taskENTER_CRITICAL();
    *out = g_gimbal_yaw.control;
    taskEXIT_CRITICAL();
    return 1;
}
/* 仅复制在线电机的编码器反馈，惯性航向见 Yaw 控制状态。 */
int GimbalControl_GetYawState(DjiMotorStateData_t *out)
{
    return s_gimbal_initialized && g_gimbal_yaw.online && DjiMotor_GetState(g_gimbal_yaw.motor, out);
}
/* 复制电机库保存的输出，读取成功不代表电调已收到指令。 */
int GimbalControl_GetYawOutput(DjiMotorOutputData_t *out)
{
    return s_gimbal_initialized && DjiMotor_GetOutput(g_gimbal_yaw.motor, out);
}
/* 只返回本拍在线的 Pitch 电机反馈，保留原 CAN 时间戳。 */
int GimbalControl_GetPitchState(DjiMotorStateData_t *out)
{
    return s_gimbal_initialized && g_gimbal_pitch.online && DjiMotor_GetState(g_gimbal_pitch.motor, out);
}
/* 复制电机库的单圈目标和环路配置，角度参考为编码器零点。 */
int GimbalControl_GetPitchControl(DjiMotorControlData_t *out)
{
    return s_gimbal_initialized && DjiMotor_GetControl(g_gimbal_pitch.motor, out);
}
/* 复制最近一次输出，速度参考与实际转速分别保存在输出和反馈中。 */
int GimbalControl_GetPitchOutput(DjiMotorOutputData_t *out)
{
    return s_gimbal_initialized && DjiMotor_GetOutput(g_gimbal_pitch.motor, out);
}
/* 返回Yaw当前是否具备运行条件，用于本拍跟随决策和观测。 */
int GimbalControl_IsRunning(void)
{
    return g_gimbal_yaw.running;
}
/* 返回本拍是否用小电脑绝对目标；只表示输入来源，不授予输出许可。 */
int GimbalControl_IsAutoAiming(void)
{
    return s_gimbal_aim_active;
}
/* ===== 在线调参 ===== */

/* 主机修改APP惯性环的一项增益；不访问电机PID，也不重置计算历史。 */
int GimbalControl_SetYawPidParameter(GimbalPidLoop_e loop, GimbalPidParameter_e field, float value)
{
    GimbalPidConfig_t pid;
    int accepted;
    if (!s_gimbal_initialized || (unsigned)loop > GIMBAL_POSITION_PID) return 0;
    taskENTER_CRITICAL();
    pid = loop == GIMBAL_SPEED_PID ? g_gimbal_yaw.control.speed_pid : g_gimbal_yaw.control.position_pid;
    switch (field)
    {
    case GIMBAL_PID_KP: pid.kp = value; break;
    case GIMBAL_PID_KI: pid.ki = value; break;
    case GIMBAL_PID_KD: pid.kd = value; break;
    case GIMBAL_PID_FILTER_TIME: pid.derivative_tau_s = value; break;
    default:
        taskEXIT_CRITICAL();
        return 0;
    }
    accepted = GimbalPid_IsConfigValid(&pid, loop);
    if (accepted)
    {
        if (loop == GIMBAL_SPEED_PID) g_gimbal_yaw.control.speed_pid = pid;
        else g_gimbal_yaw.control.position_pid = pid;
    }
    taskEXIT_CRITICAL();
    return accepted;
}
/* 主机只改指定Kp；完整PID候选仍由电机库校验并发布。 */
int GimbalControl_SetPitchKp(DjiMotorPidLoop_e loop, float value)
{
    DjiMotorControlData_t control;
    DjiMotorPidConfig_t pid;
    int accepted = 0;
    if (!s_gimbal_initialized || (unsigned)loop > DJI_MOTOR_POSITION_PID) return 0;
    taskENTER_CRITICAL();
    if (DjiMotor_GetControl(g_gimbal_pitch.motor, &control))
    {
        pid = loop == DJI_MOTOR_SPEED_PID ? control.speed_pid : control.position_pid;
        pid.kp = value;
        accepted = DjiMotor_SetPid(g_gimbal_pitch.motor, loop, pid.kp, pid.ki, pid.kd);
    }
    taskEXIT_CRITICAL();
    return accepted;
}
