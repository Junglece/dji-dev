/* 单电机输入校验；不保存默认参数、不修改控制状态。 */
#ifndef VALIDATE_DJI_MOTOR_H
#define VALIDATE_DJI_MOTOR_H

#include "dji_motor.h"

/* 内部校验接口，不是APP日常控制API。 */
/* 校验指定环的完整PID参数组。 */
int DjiMotorValidate_IsPidValid(const DjiMotorPidConfig_t *pid, DjiMotorPidLoop_e loop);
/* 校验装配配置和增益，protocol_limit来自型号协议。 */
int DjiMotorValidate_IsConfigValid(const DjiMotorConfig_t *config, int16_t protocol_limit);
/* 校验完整模式/目标候选，非法时由调用者保持原活动值。 */
int DjiMotorValidate_IsRequestValid(const DjiMotorConfig_t *config, const DjiMotorRequest_t *request);

#endif
