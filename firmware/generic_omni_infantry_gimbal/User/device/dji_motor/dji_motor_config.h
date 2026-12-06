#ifndef DJI_MOTOR_CONFIG_H
#define DJI_MOTOR_CONFIG_H

#include "dji_motor.h"

#define DJI_MOTOR_DEFAULT_POWER_LIMIT_W 0.0f

/* Existing M3508/C620 fit. C610 and GM6020 use the same equation with zero coefficients. */
#define DJI_MOTOR_M3508_POWER_MODEL {20.0f / 16384.0f, 1.01994012f, -0.00667557f, \
                                   -0.00060801f, 0.01563177f, 0.38979390f, 0.00001769f}
#define DJI_MOTOR_UNCALIBRATED_POWER_MODEL {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}

/* App-specific mechanical and power participation settings use DjiMotorConfig_t in its Config.h.
 * The neutral seed leaves every slot uninitialized. */

#endif
