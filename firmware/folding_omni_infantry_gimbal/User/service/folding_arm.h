/* Independent MIT position targets for the folding gimbal arms. */
#ifndef FOLDING_ARM_H
#define FOLDING_ARM_H

#include "device/dm_motor/dm_motor.h"

typedef enum
{
    FOLDING_ARM_BIG,
    FOLDING_ARM_SMALL,
    FOLDING_ARM_AXIS_COUNT
} FoldingArmAxis_e;

typedef struct
{
    DmMotorConfig_t motor;
    float min_rad, max_rad;  /* Mechanical limits in the drive's position coordinates. */
    float target_rate_rad_s; /* Rate limit on the commanded position reference. */
    float kp, kd;            /* Drive MIT gains. */
} FoldingArmConfig_t;

extern const FoldingArmConfig_t FOLDING_ARM_CONFIG[FOLDING_ARM_AXIS_COUNT];

/* Call once before starting tasks. Invalid axes stay silent. */
void FoldingArm_Init(const FoldingArmConfig_t config[FOLDING_ARM_AXIS_COUNT]);
/* Called every TIM7 control tick. Ordinary submissions are scheduled at 500 Hz. */
void FoldingArm_Step(uint32_t dt_us, int output_enabled);

/* Call from Control_Task only. Angles are in rad in the drive's reference frame. */
/* Start requires a fresh disabled response and output permission. */
int FoldingArm_Start(FoldingArmAxis_e axis, float position_rad);
/* SetPosition requires an active start and rejects out-of-range targets. */
int FoldingArm_SetPosition(FoldingArmAxis_e axis, float position_rad);
/* Stop clears the target and requests disable on the next control tick. */
void FoldingArm_Stop(FoldingArmAxis_e axis);
/* Feedback carries its original RX timestamp; consumers can check its age. */
int FoldingArm_GetState(FoldingArmAxis_e axis, DmMotorState_t *out);

#endif
