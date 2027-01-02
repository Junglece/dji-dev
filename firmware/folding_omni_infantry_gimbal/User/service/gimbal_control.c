/* Yaw inertial control for the GM6020 on CAN1. */
#include "gimbal_control.h"
#include "system_timebase_1mhz.h"
#include "operator_command.h"
#include "device/bmi088/bmi088.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>


#define YAW_TWO_PI 6.28318530718f

/* ===== 默认参数和电机绑定：修改本云台从这里开始 ===== */
/* 惯性双环由APP拥有；上/中档使用相同参数。 */
const GimbalPidConfig_t YAW_SPEED_PID_CONFIG = {0.065536f, 0.0f, 0.0f, 0.0f};
const GimbalPidConfig_t YAW_POSITION_PID_CONFIG = {100.0f, 0.0f, 5.0f, 0.0f};

/* yaw设备只接受APP双环算出的effort，不再运行编码器PID。 */
const DjiMotorConfig_t YAW_MOTOR_CONFIG = {
    .control_side = DJI_MOTOR_SHAFT_SIDE,
    .direction = 1, .gear_ratio = 1.0f, .shaft_zero_rad = 0.0f,
    .max_speed_rad_s = YAW_MAX_SPEED_RAD_S, .max_position_rad = 1000.0f,
    .position_speed_limit_rad_s = YAW_MAX_SPEED_RAD_S,
    .max_command_raw = DJI_MOTOR_GM6020_VOLTAGE_MAX_RAW
};

/* Private Yaw control state. */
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

GimbalYawState_t g_gimbal_yaw = {.motor = {0u, DJI_MOTOR_GM, 0u}};
static int s_gimbal_initialized;

/* ===== 内部PID与Yaw计算 ===== */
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

/* 有符号最短圆周差(-pi,pi]，用于目标超前限幅判据。 */
static float GimbalControl_WrapSigned(float angle)
{
    angle = fmodf(angle, YAW_TWO_PI);
    if (angle > 3.14159265359f) angle -= YAW_TWO_PI;
    if (angle < -3.14159265359f) angle += YAW_TWO_PI;
    return angle;
}


/* ===== 公开初始化、控制与观测/调参接口 ===== */
/* APP绑定Yaw实例和对应CAN命令组，不在初始化时发出运动命令。 */
int GimbalControl_Init(void)
{
    g_gimbal_yaw.control.speed_pid = YAW_SPEED_PID_CONFIG;
    g_gimbal_yaw.control.position_pid = YAW_POSITION_PID_CONFIG;
    GimbalPid_Reset(&g_gimbal_yaw.speed_history);
    GimbalPid_Reset(&g_gimbal_yaw.position_history);
    s_gimbal_initialized = GimbalPid_IsConfigValid(&g_gimbal_yaw.control.speed_pid, GIMBAL_SPEED_PID) &&
                    GimbalPid_IsConfigValid(&g_gimbal_yaw.control.position_pid, GIMBAL_POSITION_PID) &&
                    DjiMotor_Init(g_gimbal_yaw.motor, DJI_MOTOR_GM6020, DJI_MOTOR_DRIVE_VOLTAGE, &YAW_MOTOR_CONFIG);
    return s_gimbal_initialized;
}

/* Yaw目标和PID仅在本模块推进；操作解释与底盘协调在各自模块完成。 */
void GimbalControl_Step(uint32_t now_us, uint32_t dt_us, int output_enabled)
{
    OperatorCommand_t input = {0};
    static SampleAge_t imu_age;
    ImuOutput_t imu;
    GimbalYawControl_t control;
    float measured_position, measured_speed, pid_output;
    int running;
    if (!s_gimbal_initialized) return; /* 初始化失败不控制，也不在周期内重试。 */
    (void)GimbalControl_GetYawControl(&control);
    control.speed_reference_rad_s = 0.0f;
    g_gimbal_yaw.online = (uint8_t)DjiMotor_UpdateFeedback(g_gimbal_yaw.motor);
    (void)OperatorCommand_GetOutput(&input);
    /* STOP 期间仍判龄，恢复时不能使用已过期的采样。 */
    running = Bmi088_GetOutput(&imu) &&
        SampleAge_IsFresh(&imu_age, imu.timestamp_us, SystemTimebase_NowUs() - imu.timestamp_us, YAW_IMU_TIMEOUT_US) &&
        g_gimbal_yaw.online && input.mode != OPERATOR_STOP && output_enabled && (imu.attitude_flags & 1u) &&
        isfinite(imu.euler_rad[2]) &&
        isfinite(imu.gyro_body_rad_s[2]);
    if (running)
    {
        measured_position = GimbalControl_WrapAngle(YAW_IMU_DIRECTION * imu.euler_rad[2]);
        measured_speed = YAW_IMU_DIRECTION * imu.gyro_body_rad_s[2];
        if (!g_gimbal_yaw.running)
        {
            control.heading_target_rad = measured_position; /* 重新启用从当前朝向开始，不追旧目标。 */
        }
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
        /* IMU航向 -> 惯性角速度参考 -> effort；编码器速度不进入这两个环。 */
        if (dt_us != 0u)
        {
            float dt_s = (float)dt_us * 0.000001f;
            control.speed_reference_rad_s = GimbalPid_Step(&g_gimbal_yaw.position_history, &control.position_pid,
                control.heading_target_rad, measured_position, dt_s, YAW_MAX_SPEED_RAD_S, YAW_TWO_PI);
            pid_output = GimbalPid_Step(&g_gimbal_yaw.speed_history, &control.speed_pid, control.speed_reference_rad_s,
                measured_speed, dt_s, 1.0f, 0.0f);
            if (!isfinite(pid_output))
            {
                pid_output = 0.0f;
                GimbalPid_Reset(&g_gimbal_yaw.speed_history);
                GimbalPid_Reset(&g_gimbal_yaw.position_history);
            }
            (void)DjiMotor_SetEffort(g_gimbal_yaw.motor, pid_output);
        }
        else
        {
            GimbalPid_Reset(&g_gimbal_yaw.speed_history);
            GimbalPid_Reset(&g_gimbal_yaw.position_history);
            DjiMotor_Stop(g_gimbal_yaw.motor);
        }

    }
    else
    {
        GimbalPid_Reset(&g_gimbal_yaw.speed_history);
        GimbalPid_Reset(&g_gimbal_yaw.position_history);
        DjiMotor_Stop(g_gimbal_yaw.motor);
    }

    taskENTER_CRITICAL();
    g_gimbal_yaw.running = (uint8_t)running;
    g_gimbal_yaw.control.heading_target_rad = control.heading_target_rad;
    g_gimbal_yaw.control.speed_reference_rad_s = control.speed_reference_rad_s;
    taskEXIT_CRITICAL();
}

/* 复制APP惯性目标、速度参考与活动增益，不读取电机的effort请求。 */
int GimbalControl_GetYawControl(GimbalYawControl_t *out)
{
    if (!s_gimbal_initialized || !out) return 0;
    taskENTER_CRITICAL();
    *out = g_gimbal_yaw.control;
    taskEXIT_CRITICAL();
    return 1;
}
/* 复制yaw反馈，不更新采样时间或执行解析。 */
int GimbalControl_GetYawState(DjiMotorStateData_t *out)
{
    return s_gimbal_initialized && g_gimbal_yaw.online && DjiMotor_GetState(g_gimbal_yaw.motor, out);
}
/* 复制yaw控制结果，不运行PID或发送命令。 */
int GimbalControl_GetYawOutput(DjiMotorOutputData_t *out)
{
    return s_gimbal_initialized && DjiMotor_GetOutput(g_gimbal_yaw.motor, out);
}
/* 返回Yaw当前是否具备运行条件，用于本拍跟随决策和观测。 */
int GimbalControl_IsRunning(void)
{
    return g_gimbal_yaw.running;
}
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
