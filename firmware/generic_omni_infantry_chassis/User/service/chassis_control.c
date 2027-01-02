/* 四轮本体速度逆解、统一缩放和逐轮控制组合。 */
#include "chassis_control.h"
#include "robot_link.h"
#include "device/dji_motor/dji_motor.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

/* 四轮45度全向逆解，输入为底盘本体系速度。轮序：左前、左后、右后、右前。
 * A=(vx-vy)/sqrt2，B=(vx+vy)/sqrt2；轮缘速度为[A-wzR,-B-wzR,-A-wzR,B-wzR]。
 * 乘减速比并除轮半径得到转子rad/s；安装符号在APP目标侧映射。 */

#define CHASSIS_SQRT1_2 0.70710678118f

/* ===== 四轮绑定与各轮PID默认值 ===== */
/* 四台M3508+C620绑定CAN2。转子侧控制的gear_ratio为1，实际减速比仅在底盘逆解层换算。 */
static const DjiMotorConfig_t s_wheel_defaults = {
    .control_side = DJI_MOTOR_ROTOR_SIDE,
    .position_feedback = DJI_MOTOR_POSITION_CONTINUOUS,
    .gear_ratio = 1.0f,
    .max_speed_rad_s = CHASSIS_MOTOR_SPEED_LIMIT_RAD_S,
    .max_position_rad = 1000.0f,
    .position_speed_limit_rad_s = CHASSIS_MOTOR_SPEED_LIMIT_RAD_S,
    .max_command_raw = 16384,
    .power_limit_enabled = 1u
};

static const struct
{
    DjiMotorAddress_t address;
    int8_t direction;
    DjiMotorPidConfig_t speed_pid, position_pid;
} s_wheels[CHASSIS_WHEEL_COUNT] = {
    {{1u, DJI_MOTOR_M, 0u}, CHASSIS_WHEEL1_DIRECTION, {0.004f, 0, 0}, {1.0f, 0, 0}}, /* LF */
    {{1u, DJI_MOTOR_M, 1u}, CHASSIS_WHEEL2_DIRECTION, {0.004f, 0, 0}, {1.0f, 0, 0}}, /* LR */
    {{1u, DJI_MOTOR_M, 2u}, CHASSIS_WHEEL3_DIRECTION, {0.004f, 0, 0}, {1.0f, 0, 0}}, /* RR */
    {{1u, DJI_MOTOR_M, 3u}, CHASSIS_WHEEL4_DIRECTION, {0.004f, 0, 0}, {1.0f, 0, 0}}  /* RF */
};

ChassisControlDiag_t g_chassis_diag;
static float s_wz_applied;
static int s_chassis_init_result = -99;
ChassisPowerConfig_t g_chassis_power_config;

/* ===== 内部旋转斜坡和功率处理 ===== */
/* 按实测dt限制Wz变化率，并限制本底盘接受的最高旋转请求。 */
static float ChassisControl_RampWz(float target, uint32_t dt_us)
{
    float dt_s = (float)dt_us * 1e-6f;
    float step = CHASSIS_WZ_ACCEL_RAD_S2 * dt_s;
    if (target > CHASSIS_WZ_MAX_RAD_S) target = CHASSIS_WZ_MAX_RAD_S;
    if (target < -CHASSIS_WZ_MAX_RAD_S) target = -CHASSIS_WZ_MAX_RAD_S;
    float delta = target - s_wz_applied;

    if (delta > step)
    {
        delta = step;
    }
    else if (delta < -step)
    {
        delta = -step;
    }
    s_wz_applied += delta;
    return s_wz_applied;
}

/* APP选定四台成员和预算；功率计算仍由Device公开API完成。 */
static void ChassisControl_ApplyPowerLimit(void)
{
    ChassisPowerConfig_t config;
    ChassisControl_GetPowerConfig(&config);
    (void)DjiMotor_SetPowerLimit(config.enabled ? config.limit_w : 0.0f);
}

static void ChassisControl_DriveWheels(const RobotLinkCommand_t *command, uint32_t dt_us)
{
    float vx, vy, wz, a, b, rot, k, target[CHASSIS_WHEEL_COUNT], maxabs, scale;
    uint8_t i;

    vx = command->vx_mm_s * 0.001f * CHASSIS_TRANSLATION_GAIN;
    vy = command->vy_mm_s * 0.001f * CHASSIS_TRANSLATION_GAIN;
    /* 车身合速度限幅与轮速限幅分开；不因不同发送端而突破本底盘目标范围。 */
    {
        float speed_squared = vx * vx + vy * vy;
        if (speed_squared > CHASSIS_TRANSLATION_MAX_M_S * CHASSIS_TRANSLATION_MAX_M_S)
        {
            float translation_scale = CHASSIS_TRANSLATION_MAX_M_S / sqrtf(speed_squared);
            vx *= translation_scale;
            vy *= translation_scale;
        }
    }
    wz = ChassisControl_RampWz(command->wz_mrad_s * 0.001f * CHASSIS_WZ_GAIN, dt_us);

    a = CHASSIS_SQRT1_2 * (vx - vy);
    b = CHASSIS_SQRT1_2 * (vx + vy);
    rot = wz * CHASSIS_ROTATION_RADIUS_M;
    k = CHASSIS_GEAR_RATIO / CHASSIS_WHEEL_RADIUS_M;

    target[0] = ( a - rot) * k;   /* 左前 */
    target[1] = (-b - rot) * k;   /* 左后 */
    target[2] = (-a - rot) * k;   /* 右后 */
    target[3] = ( b - rot) * k;   /* 右前 */

    /* 四轮统一缩放：保住转向意图，不把单轮削平。 */
    maxabs = 0.0f;
    for (i = 0u; i < CHASSIS_WHEEL_COUNT; i++)
    {
        float m = fabsf(target[i]);
        if (m > maxabs)
        {
            maxabs = m;
        }
    }
    scale = 1.0f;
    if (maxabs > CHASSIS_MAX_ROTOR_RAD_S)
    {
        scale = CHASSIS_MAX_ROTOR_RAD_S / maxabs;
        for (i = 0u; i < CHASSIS_WHEEL_COUNT; i++)
        {
            target[i] *= scale;
        }
    }
    g_chassis_diag.scale = scale;
    g_chassis_diag.applied_wz_rad_s = wz;

    /* 写目标并算这一拍。 */
    for (i = 0u; i < CHASSIS_WHEEL_COUNT; i++)
    {
        /* 转子侧PID仍用原始反馈；安装方向只映射目标，不单独翻输出。 */
        target[i] *= (float)s_wheels[i].direction;
        g_chassis_diag.target_rotor_rad_s[i] = target[i];
        (void)DjiMotor_SetPidSpeed(s_wheels[i].address, target[i], dt_us);
    }
}

/* ===== 公开初始化与本拍控制 ===== */
/* 调度器前建立四台实例及命令组；返回0成功，负值只禁用电机控制。 */
int ChassisControl_Init(void)
{
    uint8_t i;

    s_chassis_init_result = -99;
    g_chassis_diag = (ChassisControlDiag_t){0};
    g_chassis_power_config.limit_w = CHASSIS_POWER_LIMIT_W;
    g_chassis_power_config.enabled = CHASSIS_POWER_LIMIT_ENABLED;
    for (i = 0u; i < CHASSIS_WHEEL_COUNT; i++)
    {
        DjiMotorConfig_t config = s_wheel_defaults;
        config.direction = s_wheels[i].direction;
        config.speed_pid = s_wheels[i].speed_pid;
        config.position_pid = s_wheels[i].position_pid;
        if (!DjiMotor_Init(s_wheels[i].address, DJI_MOTOR_M3508_C620, DJI_MOTOR_DRIVE_CURRENT, &config))
        {
            s_chassis_init_result = -1;
            return -1;
        }
    }
    s_wz_applied = 0.0f;
    s_chassis_init_result = 0;
    return 0;
}

/* 返回启动结果，供主机读取，不在运行期重试初始化。 */
int ChassisControl_InitResult(void)
{
    return s_chassis_init_result;
}

/* 消费本拍已接收的运动命令，计算四轮输出；不读CAN或解释线格式。 */
void ChassisControl_Step(uint32_t now_us, uint32_t dt_us, int output_allowed)
{
    (void)now_us;
    RobotLinkCommand_t command = {0};
    uint32_t age_ms = 0u;
    uint8_t i;
    int enabled;

    g_chassis_diag.steps++;

    /* 取RobotLink的合法命令副本，读取不改变原始接收时间。 */
    (void)RobotLink_GetCommand(&command);

    if (command.valid != 0u)
    {
        /* 帧可能在本拍开始之后到达，必须用读取之后的时刻计算年龄。 */
        age_ms = (SystemTimebase_NowUs() - command.rx_timestamp_us) / 1000u;
    }
    g_chassis_diag.age_ms = (float)age_ms;
    if (s_chassis_init_result != 0)
    {
        return; /* 电机失败不阻断板间接收与主机观测。 */
    }

    /* 使能判定：输出门控 + 有合法帧 + bit0 运动使能 + 未超龄。 */
    enabled = (output_allowed != 0) ? 1 : 0;
    if (command.valid == 0u)
    {
        enabled = 0;
        g_chassis_diag.zero_cmd_invalid++;
    }
    else if (age_ms >= CHASSIS_CMD_TIMEOUT_MS)
    {
        RobotLink_ExpireCommand();
        enabled = 0;
        g_chassis_diag.zero_cmd_timeout++;
    }
    else if ((command.flags & ROBOT_LINK_FLAG_MOTION_ENABLE) == 0u)
    {
        enabled = 0;
        g_chassis_diag.zero_cmd_flag++;
    }
    else if (output_allowed == 0)
    {
        g_chassis_diag.zero_cmd_gate++;
    }

    /* 逐台读取最新反馈；旧帧仍按原CAN接收时间判断年龄。 */
    for (i = 0u; i < CHASSIS_WHEEL_COUNT; i++)
    {
        (void)DjiMotor_UpdateFeedback(s_wheels[i].address);
    }

    /* 不使能：停机 + 斜坡归零，目标也清零。 */
    if (enabled == 0)
    {
        s_wz_applied = 0.0f;
        g_chassis_diag.scale = 0.0f;
        g_chassis_diag.applied_wz_rad_s = 0.0f;
        g_chassis_diag.enabled = 0u;
        for (i = 0u; i < CHASSIS_WHEEL_COUNT; i++)
        {
            g_chassis_diag.target_rotor_rad_s[i] = 0.0f;
            DjiMotor_Stop(s_wheels[i].address);
        }
        ChassisControl_ApplyPowerLimit();
        return;
    }

    g_chassis_diag.active_steps++;
    g_chassis_diag.enabled = 1u;

    ChassisControl_DriveWheels(&command, dt_us);
    /* 全部PID算完后处理四轮总功率；CAN提交仍在task_control。 */
    ChassisControl_ApplyPowerLimit();
}

/* ===== 公开调参和结果读取 ===== */
/* 校验预算的有限值和调参范围，仅替换RAM预算。 */
int ChassisControl_SetPowerLimit(float limit_w)
{
    if (!isfinite(limit_w) || limit_w < 0.0f || limit_w > CHASSIS_POWER_LIMIT_MAX_W)
        return 0;
    taskENTER_CRITICAL();
    g_chassis_power_config.limit_w = limit_w;
    taskEXIT_CRITICAL();
    return 1;
}

/* 观察模式与限制模式显式切换，不隐式复位或恢复电机。 */
int ChassisControl_SetPowerLimitEnabled(int enabled)
{
    if (enabled != 0 && enabled != 1) return 0;
    taskENTER_CRITICAL();
    g_chassis_power_config.enabled = (uint8_t)enabled;
    taskEXIT_CRITICAL();
    return 1;
}

/* 主机与控制拍各取一份完整配置，避免混用两次读取。 */
void ChassisControl_GetPowerConfig(ChassisPowerConfig_t *out)
{
    if (!out) return;
    taskENTER_CRITICAL();
    *out = g_chassis_power_config;
    taskEXIT_CRITICAL();
}

/* Submit the board's motor outputs, then publish this cycle's power result with chassis diagnostics. */
void ChassisControl_Submit(int output_allowed)
{
    DjiMotorPowerResult_t power;
    (void)DjiMotor_Submit(output_allowed, &power);
    taskENTER_CRITICAL();
    g_chassis_diag.power = power;
    taskEXIT_CRITICAL();
}

/* 主机复制完整诊断时，阻止控制任务在复制中途更新。 */
void ChassisControl_GetDiag(ChassisControlDiag_t *out)
{
    if (out != 0)
    {
        taskENTER_CRITICAL();
        *out = g_chassis_diag;
        taskEXIT_CRITICAL();
    }
}

/* 只复制公开电机数据；未初始化返回0，缺失或过期反馈明确标无效。 */
int ChassisControl_GetMotorView(uint8_t index, ChassisMotorView_t *out)
{
    DjiMotorStateData_t st;
    DjiMotorOutputData_t ot;

    if ((out == 0) || (index >= CHASSIS_WHEEL_COUNT) || s_chassis_init_result != 0)
    {
        return 0;
    }
    taskENTER_CRITICAL();
    out->target_rotor_rad_s = g_chassis_diag.target_rotor_rad_s[index];
    out->meas_speed_rad_s = 0.0f;
    out->command_raw = 0.0f;
    out->requested_command_raw = 0.0f;
    out->temperature_c = 0.0f;
    out->feedback_reads = 0u;
    out->online = 0u;
    out->feedback_valid = 0u;
    out->temperature_valid = 0u;

    if (DjiMotor_GetState(s_wheels[index].address, &st) != 0)
    {
        out->meas_speed_rad_s = st.motor_speed_rad_s;
        out->temperature_c = st.temperature_c;
        out->feedback_reads = st.feedback_reads;
        out->feedback_valid = (uint8_t)(
            (uint32_t)(SystemTimebase_NowUs() - st.rx_timestamp_us) < DJI_MOTOR_FEEDBACK_TIMEOUT_US);
        out->temperature_valid = (uint8_t)(out->feedback_valid &&
            (st.valid_mask & DJI_MOTOR_STATE_VALID_TEMPERATURE));
    }
    if (DjiMotor_GetOutput(s_wheels[index].address, &ot) != 0)
    {
        out->online = ot.online;
        out->command_raw = (float)ot.command_after_power_limit_raw;
        out->requested_command_raw = (float)ot.command_before_power_limit_raw;
    }
    taskEXIT_CRITICAL();
    return 1;
}
