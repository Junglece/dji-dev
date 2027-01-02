/* 发射机构速度控制，电调绑定与运行参数集中在本文件。 */
#include "shooter_control.h"
#include "operator_command.h"
#include "robot_link.h"
#include "system_timebase_1mhz.h"

#define SHOOTER_CAN_BUS 1u /* CAN2 */
#define SHOOTER_LEFT_SLOT 0u
#define SHOOTER_RIGHT_SLOT 1u
#define SHOOTER_FEED_SLOT 2u
#define SHOOTER_WHEEL_ROTOR_RPM 6500.0f
#define SHOOTER_FEED_ROTOR_RPM 2500.0f
#define SHOOTER_READY_RATIO 0.90f
#define SHOOTER_TEMP_LIMIT_C 50.0f
#define SHOOTER_RAD_PER_RPM (6.28318530718f / 60.0f)
#define SHOOTER_MAX_RAW 16384

enum { SHOOTER_LEFT, SHOOTER_RIGHT, SHOOTER_FEED };
static const DjiMotorAddress_t s_shooter_motors[SHOOTER_MOTOR_COUNT] = {
    {SHOOTER_CAN_BUS, DJI_MOTOR_M, SHOOTER_LEFT_SLOT},
    {SHOOTER_CAN_BUS, DJI_MOTOR_M, SHOOTER_RIGHT_SLOT},
    {SHOOTER_CAN_BUS, DJI_MOTOR_M, SHOOTER_FEED_SLOT}
};
static int s_shooter_initialized;
static int s_shooter_off_observed;
static int s_shooter_feed_running;
static SampleAge_t s_vision_age; /* 视觉许可帧的过期锁存，与云台目标同一判断方式。 */

/* 旧项目用转子RPM误差算raw，本库用rad/s误差算归一化effort。 */
static const DjiMotorPidConfig_t WHEEL_SPEED_PID = {
    .kp = 5.0f / (SHOOTER_MAX_RAW * SHOOTER_RAD_PER_RPM)
};
static const DjiMotorPidConfig_t FEED_RUN_PID = {
    .kp = 10.0f / (SHOOTER_MAX_RAW * SHOOTER_RAD_PER_RPM),
    .ki = 10.0f / (SHOOTER_MAX_RAW * SHOOTER_RAD_PER_RPM)
};
static const DjiMotorPidConfig_t FEED_BRAKE_PID = {
    .kp = 10.0f / (SHOOTER_MAX_RAW * SHOOTER_RAD_PER_RPM)
};

/* 登记三个电机槽位。初始化失败时保持未就绪，周期入口直接返回。 */
int ShooterControl_Init(void)
{
    DjiMotorConfig_t config = {
        .direction = 1,
        .control_side = DJI_MOTOR_ROTOR_SIDE,
        .max_position_rad = 1.0f, .max_command_raw = SHOOTER_MAX_RAW
    };
    unsigned i;
    s_shooter_initialized = 0;
    s_shooter_off_observed = 0;
    s_shooter_feed_running = 0;
    s_vision_age = (SampleAge_t){0};
    for (i = 0u; i < SHOOTER_MOTOR_COUNT; ++i)
    {
        const int feed = i == SHOOTER_FEED;
        config.max_speed_rad_s = (feed ? SHOOTER_FEED_ROTOR_RPM : SHOOTER_WHEEL_ROTOR_RPM) * SHOOTER_RAD_PER_RPM;
        config.position_speed_limit_rad_s = config.max_speed_rad_s;
        config.speed_pid = feed ? FEED_BRAKE_PID : WHEEL_SPEED_PID;
        if (!DjiMotor_Init(s_shooter_motors[i], DJI_MOTOR_M3508_C620, DJI_MOTOR_DRIVE_CURRENT, &config))
            return 0;
    }
    s_shooter_initialized = 1;
    return 1;
}

/* 按电调反馈的原始接收时间判龄，温度达到上限即判为不可用。 */
static int FeedbackReady(DjiMotorAddress_t motor, uint32_t now_us, DjiMotorStateData_t *sample)
{
    return DjiMotor_GetState(motor, sample) &&
           (uint32_t)(now_us - sample->rx_timestamp_us) < DJI_MOTOR_FEEDBACK_TIMEOUT_US &&
           sample->temperature_c < SHOOTER_TEMP_LIMIT_C;
}

/* 档位请求、视觉发射许可和轮速反馈在同一拍决定拨盘目标。 */
void ShooterControl_Step(uint32_t now_us, uint32_t dt_us, int output_enabled)
{
    const float wheel = SHOOTER_WHEEL_ROTOR_RPM * SHOOTER_RAD_PER_RPM;
    const float ready_speed = (SHOOTER_WHEEL_ROTOR_RPM * SHOOTER_READY_RATIO) * SHOOTER_RAD_PER_RPM;
    DjiMotorAddress_t feed_motor = s_shooter_motors[SHOOTER_FEED];
    OperatorCommand_t input = {0};
    RobotLinkAutoAimTarget_t target = {0};
    DjiMotorStateData_t left = {0}, right = {0}, feed = {0};
    int wheels_enabled, spin, feed_enabled, permit_feed, vision_allowed = 1;
    int online[SHOOTER_MOTOR_COUNT];
    unsigned i;
    if (!s_shooter_initialized)
        return;
    (void)OperatorCommand_GetOutput(&input);
    /* 系统禁止输出、遥控失联或右拨杆STOP后，须重新读到左拨杆下档。 */
    if (!output_enabled || !input.remote_online || input.mode == OPERATOR_STOP)
        s_shooter_off_observed = 0;
    else if (input.shooter == OPERATOR_SHOOTER_OFF)
        s_shooter_off_observed = 1;

    for (i = 0u; i < SHOOTER_MOTOR_COUNT; ++i)
        online[i] = DjiMotor_UpdateFeedback(s_shooter_motors[i]);
    now_us = SystemTimebase_NowUs(); /* 可能刚读到本拍开始后到达的反馈。 */
    /* 与云台目标同一时效判断：同一帧过期后须换新帧，微秒计数器整圈回绕也不复活；
     * 读不到或已过期按小电脑离线处理，视觉限制解除。 */
    if (RobotLink_GetAutoAimTarget(&target) &&
        SampleAge_IsFresh(&s_vision_age, target.rx_timestamp_us, now_us - target.rx_timestamp_us,
                          ROBOT_LINK_PC_TARGET_TIMEOUT_US))
        vision_allowed = target.fire_allowed != 0u;
    wheels_enabled = s_shooter_off_observed && online[SHOOTER_LEFT] && online[SHOOTER_RIGHT] &&
                     FeedbackReady(s_shooter_motors[SHOOTER_LEFT], now_us, &left) &&
                     FeedbackReady(s_shooter_motors[SHOOTER_RIGHT], now_us, &right);
    spin = input.shooter != OPERATOR_SHOOTER_OFF;
    feed_enabled = s_shooter_off_observed && online[SHOOTER_FEED] && FeedbackReady(feed_motor, now_us, &feed);
    permit_feed = feed_enabled && wheels_enabled && input.shooter == OPERATOR_SHOOTER_FEED &&
                  left.motor_speed_rad_s >= ready_speed && right.motor_speed_rad_s <= -ready_speed &&
                  vision_allowed;
    if (wheels_enabled)
    {
        /* 零速目标仍由速度环制动，电机未停稳时电流指令可能非零。 */
        (void)DjiMotor_SetPidSpeed(s_shooter_motors[SHOOTER_LEFT], spin ? wheel : 0.0f, dt_us);
        (void)DjiMotor_SetPidSpeed(s_shooter_motors[SHOOTER_RIGHT], spin ? -wheel : 0.0f, dt_us);
    }
    else
    {
        DjiMotor_Stop(s_shooter_motors[SHOOTER_LEFT]);
        DjiMotor_Stop(s_shooter_motors[SHOOTER_RIGHT]);
    }
    if (permit_feed != s_shooter_feed_running)
    {
        /* 制动用P环并清除供弹积分，避免零速目标下继续推拨盘。 */
        const DjiMotorPidConfig_t *pid = permit_feed ? &FEED_RUN_PID : &FEED_BRAKE_PID;
        (void)DjiMotor_SetPid(feed_motor, DJI_MOTOR_SPEED_PID, pid->kp, pid->ki, pid->kd);
        s_shooter_feed_running = permit_feed;
    }
    if (feed_enabled)
        (void)DjiMotor_SetPidSpeed(feed_motor, permit_feed ? SHOOTER_FEED_ROTOR_RPM * SHOOTER_RAD_PER_RPM : 0.0f, dt_us);
    else
        DjiMotor_Stop(feed_motor);
}
