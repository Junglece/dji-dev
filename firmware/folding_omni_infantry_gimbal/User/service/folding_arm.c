#include "folding_arm.h"
#include "system_state.h"
#include "system_timebase_1mhz.h"
#include <math.h>

#define FOLDING_ARM_PERIOD_US 2000u
#define FOLDING_ARM_ENABLE_TIMEOUT_US DM_MOTOR_FEEDBACK_TIMEOUT_US

/* DM4340. Fill the measured range, travel, target rate and gains for each arm. */
const FoldingArmConfig_t FOLDING_ARM_CONFIG[FOLDING_ARM_AXIS_COUNT] = {
    [FOLDING_ARM_BIG] = {.motor = {.bus = 1u, .slot = 0u, .mode = DM_MOTOR_MODE_MIT}},
    [FOLDING_ARM_SMALL] = {.motor = {.bus = 1u, .slot = 1u, .mode = DM_MOTOR_MODE_MIT}}
};

typedef enum
{
    ARM_STOPPED,
    ARM_ENABLING,
    ARM_TRACKING
} FoldingArmPhase_e;

typedef struct
{
    DmMotor_t motor;
    FoldingArmConfig_t config;
    float target_rad, reference_rad;
    uint32_t start_us, disable_us;
    FoldingArmPhase_e phase;
    uint8_t ready, disable_pending, waiting_for_disabled;
} FoldingArm_t;

FoldingArm_t g_folding_arms[FOLDING_ARM_AXIS_COUNT];
static uint32_t s_folding_period_us = FOLDING_ARM_PERIOD_US;

static int WithinTravel(const FoldingArmConfig_t *config, float position_rad)
{
    return position_rad >= config->min_rad && position_rad <= config->max_rad;
}

static int ReadFresh(FoldingArm_t *arm, uint32_t now_us, DmMotorState_t *state)
{
    return DmMotor_GetState(&arm->motor, state) &&
           (uint32_t)(now_us - state->rx_timestamp_us) < DM_MOTOR_FEEDBACK_TIMEOUT_US;
}

void FoldingArm_Init(const FoldingArmConfig_t config[FOLDING_ARM_AXIS_COUNT])
{
    unsigned i;
    for (i = 0u; i < FOLDING_ARM_AXIS_COUNT; ++i)
    {
        FoldingArm_t *arm = &g_folding_arms[i];
        const FoldingArmConfig_t *c = &config[i];
        if (c->motor.mode == DM_MOTOR_MODE_MIT &&
            isfinite(c->min_rad) && isfinite(c->max_rad) &&
            c->min_rad < c->max_rad && c->min_rad >= -c->motor.range.position_rad &&
            c->max_rad <= c->motor.range.position_rad &&
            c->target_rate_rad_s > 0.0f && c->target_rate_rad_s <= c->motor.range.speed_rad_s &&
            c->kp > 0.0f && c->kp <= DM_MOTOR_KP_MAX && c->kd >= 0.0f && c->kd <= DM_MOTOR_KD_MAX &&
            DmMotor_Init(&arm->motor, &c->motor))
        {
            arm->config = *c;
            arm->ready = 1u;
        }
    }
}

int FoldingArm_Start(FoldingArmAxis_e axis, float position_rad)
{
    FoldingArm_t *arm;
    DmMotorState_t state;
    uint32_t now_us;
    if ((unsigned)axis >= FOLDING_ARM_AXIS_COUNT) return 0;
    arm = &g_folding_arms[axis];
    if (!arm->ready || arm->phase != ARM_STOPPED || arm->disable_pending ||
        arm->waiting_for_disabled || !SystemState_OutputAllowed() ||
        !WithinTravel(&arm->config, position_rad))
        return 0;
    now_us = SystemTimebase_NowUs();
    if (!ReadFresh(arm, now_us, &state) || state.status != DM_MOTOR_STATUS_DISABLED ||
        !WithinTravel(&arm->config, state.position_rad))
        return 0;
    arm->target_rad = position_rad;
    arm->start_us = now_us;
    arm->phase = ARM_ENABLING;
    return 1;
}

int FoldingArm_SetPosition(FoldingArmAxis_e axis, float position_rad)
{
    FoldingArm_t *arm;
    if ((unsigned)axis >= FOLDING_ARM_AXIS_COUNT) return 0;
    arm = &g_folding_arms[axis];
    if (arm->phase == ARM_STOPPED || !WithinTravel(&arm->config, position_rad)) return 0;
    arm->target_rad = position_rad;
    return 1;
}

static void Stop(FoldingArm_t *arm)
{
    if (arm->phase == ARM_STOPPED) return;
    arm->phase = ARM_STOPPED;
    arm->target_rad = 0.0f;
    DmMotor_Disable(&arm->motor);
    arm->disable_pending = 1u;
}

void FoldingArm_Stop(FoldingArmAxis_e axis)
{
    if ((unsigned)axis < FOLDING_ARM_AXIS_COUNT) Stop(&g_folding_arms[axis]);
}

int FoldingArm_GetState(FoldingArmAxis_e axis, DmMotorState_t *out)
{
    return (unsigned)axis < FOLDING_ARM_AXIS_COUNT &&
           DmMotor_GetState(&g_folding_arms[axis].motor, out);
}

static DmMotorMit_t BuildMit(const FoldingArm_t *arm, const DmMotorState_t *state)
{
    DmMotorMit_t target = {.kp = arm->config.kp, .kd = arm->config.kd};
    if (arm->phase == ARM_TRACKING)
    {
        float max_step = arm->config.target_rate_rad_s * (FOLDING_ARM_PERIOD_US * 1e-6f);
        float error = arm->target_rad - arm->reference_rad;
        target.position_rad = arm->reference_rad + fmaxf(-max_step, fminf(error, max_step));
    }
    else
    {
        /* The first MIT command holds the measured position after enable is confirmed. */
        target.position_rad = state->position_rad;
    }
    return target;
}

static int CanContinue(const FoldingArm_t *arm, const DmMotorState_t *state, uint32_t now_us)
{
    if (!WithinTravel(&arm->config, state->position_rad)) return 0;
    if (state->status == DM_MOTOR_STATUS_ENABLED) return 1;
    return state->status == DM_MOTOR_STATUS_DISABLED && arm->phase == ARM_ENABLING &&
           (uint32_t)(now_us - arm->start_us) < FOLDING_ARM_ENABLE_TIMEOUT_US;
}

static void StepAxis(FoldingArm_t *arm, int due, int output_enabled)
{
    DmMotorState_t state;
    uint32_t now_us;
    int fresh;
    if (!arm->ready) return;
    (void)DmMotor_UpdateFeedback(&arm->motor);
    now_us = SystemTimebase_NowUs();
    fresh = ReadFresh(arm, now_us, &state);
    output_enabled = output_enabled && SystemState_OutputAllowed();

    if (arm->waiting_for_disabled && fresh && state.status == DM_MOTOR_STATUS_DISABLED &&
        (uint32_t)(now_us - state.rx_timestamp_us) < (uint32_t)(now_us - arm->disable_us))
        arm->waiting_for_disabled = 0u;

    if (arm->phase != ARM_STOPPED &&
        (!output_enabled || !fresh || !CanContinue(arm, &state, now_us)))
        Stop(arm);

    if (due && arm->phase != ARM_STOPPED)
    {
        DmMotorMit_t target = BuildMit(arm, &state);
        if (DmMotor_SetMit(&arm->motor, &target))
        {
            if (DmMotor_Submit(&arm->motor, now_us, output_enabled) &&
                state.status == DM_MOTOR_STATUS_ENABLED)
            {
                arm->reference_rad = target.position_rad;
                arm->phase = ARM_TRACKING;
            }
            return;
        }
        Stop(arm);
    }

    if (due || arm->disable_pending)
    {
        int accepted = DmMotor_Submit(&arm->motor, now_us, 0);
        if (accepted && arm->disable_pending)
        {
            arm->disable_pending = 0u;
            arm->waiting_for_disabled = 1u;
            arm->disable_us = now_us;
        }
    }
}

void FoldingArm_Step(uint32_t dt_us, int output_enabled)
{
    unsigned i;
    int due;
    /* TIM7 provides elapsed time even when notifications coalesce. Skip missed sends. */
    s_folding_period_us += dt_us % FOLDING_ARM_PERIOD_US;
    due = s_folding_period_us >= FOLDING_ARM_PERIOD_US || dt_us >= FOLDING_ARM_PERIOD_US;
    s_folding_period_us %= FOLDING_ARM_PERIOD_US;
    for (i = 0u; i < FOLDING_ARM_AXIS_COUNT; ++i)
        StepAxis(&g_folding_arms[i], due, output_enabled);
}
