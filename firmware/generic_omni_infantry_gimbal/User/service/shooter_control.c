/* 发射机构速度控制，电调绑定与运行参数集中在本文件。 */
#include "shooter_control.h"
#include "operator_command.h"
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
static const DjiMotorAddress_t s_motors[SHOOTER_MOTOR_COUNT] = {
    {SHOOTER_CAN_BUS, DJI_MOTOR_M, SHOOTER_LEFT_SLOT},
    {SHOOTER_CAN_BUS, DJI_MOTOR_M, SHOOTER_RIGHT_SLOT},
    {SHOOTER_CAN_BUS, DJI_MOTOR_M, SHOOTER_FEED_SLOT}
};
static int s_initialized;
static int s_off_observed;
static int s_feed_running;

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

int ShooterControl_Init(void)
{
    DjiMotorConfig_t config = {
        .direction = 1,
        .control_side = DJI_MOTOR_ROTOR_SIDE,
        .max_position_rad = 1.0f, .max_command_raw = SHOOTER_MAX_RAW
    };
    unsigned i;
    s_initialized = 0;
    s_off_observed = 0;
    s_feed_running = 0;
    for (i = 0u; i < SHOOTER_MOTOR_COUNT; ++i)
    {
        const int feed = i == SHOOTER_FEED;
        config.max_speed_rad_s = (feed ? SHOOTER_FEED_ROTOR_RPM : SHOOTER_WHEEL_ROTOR_RPM) * SHOOTER_RAD_PER_RPM;
        config.position_speed_limit_rad_s = config.max_speed_rad_s;
        config.speed_pid = feed ? FEED_BRAKE_PID : WHEEL_SPEED_PID;
        if (!DjiMotor_Init(s_motors[i], DJI_MOTOR_M3508_C620, DJI_MOTOR_DRIVE_CURRENT, &config))
            return 0;
    }
    s_initialized = 1;
    return 1;
}

/* 使用原CAN接收时间及旧版50°C门槛判断当前机构反馈。 */
static int FeedbackReady(DjiMotorAddress_t motor, uint32_t now_us, DjiMotorStateData_t *sample)
{
    return DjiMotor_GetState(motor, sample) &&
           (uint32_t)(now_us - sample->rx_timestamp_us) < DJI_MOTOR_FEEDBACK_TIMEOUT_US &&
           sample->temperature_c < SHOOTER_TEMP_LIMIT_C;
}

/* 档位请求和轮速反馈在同一拍决定拨盘目标。 */
void ShooterControl_Step(uint32_t now_us, uint32_t dt_us, int output_enabled)
{
    const float wheel = SHOOTER_WHEEL_ROTOR_RPM * SHOOTER_RAD_PER_RPM;
    const float ready_speed = (SHOOTER_WHEEL_ROTOR_RPM * SHOOTER_READY_RATIO) * SHOOTER_RAD_PER_RPM;
    DjiMotorAddress_t feed_motor = s_motors[SHOOTER_FEED];
    OperatorCommand_t input = {0};
    DjiMotorStateData_t left = {0}, right = {0}, feed = {0};
    int wheels_enabled, spin, feed_enabled, permit_feed;
    int online[SHOOTER_MOTOR_COUNT];
    unsigned i;
    if (!s_initialized)
        return;
    (void)OperatorCommand_GetOutput(&input);
    if (!output_enabled || !input.remote_online)
        s_off_observed = 0;
    else if (input.shooter == OPERATOR_SHOOTER_OFF)
        s_off_observed = 1;

    for (i = 0u; i < SHOOTER_MOTOR_COUNT; ++i)
        online[i] = DjiMotor_UpdateFeedback(s_motors[i]);
    now_us = SystemTimebase_NowUs(); /* 可能刚读到本拍开始后到达的反馈。 */
    wheels_enabled = s_off_observed && online[SHOOTER_LEFT] && online[SHOOTER_RIGHT] &&
                     FeedbackReady(s_motors[SHOOTER_LEFT], now_us, &left) &&
                     FeedbackReady(s_motors[SHOOTER_RIGHT], now_us, &right);
    spin = input.shooter != OPERATOR_SHOOTER_OFF;
    feed_enabled = s_off_observed && online[SHOOTER_FEED] && FeedbackReady(feed_motor, now_us, &feed);
    permit_feed = feed_enabled && wheels_enabled && input.shooter == OPERATOR_SHOOTER_FEED &&
                  left.motor_speed_rad_s >= ready_speed && right.motor_speed_rad_s <= -ready_speed;
    if (wheels_enabled)
    {
        /* 下档保留速度环，让电流输出制动仍在旋转的摩擦轮。 */
        (void)DjiMotor_SetPidSpeed(s_motors[SHOOTER_LEFT], spin ? wheel : 0.0f, dt_us);
        (void)DjiMotor_SetPidSpeed(s_motors[SHOOTER_RIGHT], spin ? -wheel : 0.0f, dt_us);
    }
    else
    {
        DjiMotor_Stop(s_motors[SHOOTER_LEFT]);
        DjiMotor_Stop(s_motors[SHOOTER_RIGHT]);
    }
    if (permit_feed != s_feed_running)
    {
        /* 制动用P环并清除供弹积分，避免零速目标下继续推拨盘。 */
        const DjiMotorPidConfig_t *pid = permit_feed ? &FEED_RUN_PID : &FEED_BRAKE_PID;
        (void)DjiMotor_SetPid(feed_motor, DJI_MOTOR_SPEED_PID, pid->kp, pid->ki, pid->kd);
        s_feed_running = permit_feed;
    }
    if (feed_enabled)
        (void)DjiMotor_SetPidSpeed(feed_motor, permit_feed ? SHOOTER_FEED_ROTOR_RPM * SHOOTER_RAD_PER_RPM : 0.0f, dt_us);
    else
        DjiMotor_Stop(feed_motor);
}
