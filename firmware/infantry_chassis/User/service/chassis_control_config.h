/* 本底盘电机绑定、几何、方向及控制默认参数。 */
#ifndef CHASSIS_CONTROL_CONFIG_H
#define CHASSIS_CONTROL_CONFIG_H

#include <stdint.h>
#include "device/dji_motor/dji_motor.h"

/* 底盘几何、限速和控制增益是开发初值，须按实际机构测量和整定；不作为整车验收参数。 */

#define CHASSIS_WHEEL_COUNT             4u

#define CHASSIS_TRANSLATION_GAIN        0.8f       /* 继承旧工程 */
#define CHASSIS_TRANSLATION_MAX_M_S     3.0f       /* 增益后、逆解前的车身平移合速度上限。 */
#define CHASSIS_WZ_GAIN                 1.0f       /* 占位 */
#define CHASSIS_WZ_ACCEL_RAD_S2         30.0f      /* Wz斜坡加速度；不随最高速度一起变大。 */
#define CHASSIS_WZ_MAX_RAD_S            12.566371f /* 2圈/s，人工小陀螺目标范围。 */

#define CHASSIS_WHEEL_RADIUS_M          0.06f      /* 轮径120mm */
#define CHASSIS_ROTATION_RADIUS_M       0.175f     /* 对称轮轴心距350mm的一半，切向驱动 */
#define CHASSIS_GEAR_RATIO              19.0f      /* 实车确认1:19，仅本层换算。 */
#define CHASSIS_MAX_ROTOR_RAD_S         800.0f     /* 转子目标上限；超限四轮同比缩放。 */
#define CHASSIS_CMD_TIMEOUT_MS          100u       /* 占位：命令年龄上限 */

/* 首次测量只预测，不限功率。实际预算由上位机写RAM后显式启用。 */
#define CHASSIS_POWER_LIMIT_ENABLED     0u
#define CHASSIS_POWER_LIMIT_W           0.0f
#define CHASSIS_POWER_LIMIT_MAX_W       2000.0f    /* 调参输入范围，不是电机额定功率。 */

/* APP把逆解目标乘安装方向；转子侧PID使用原始反馈。库的direction另用于输出轴观测换算。 */
#define CHASSIS_WHEEL1_DIRECTION        ((int8_t)1)  /* 左前 ID1 */
#define CHASSIS_WHEEL2_DIRECTION        ((int8_t)1)  /* 左后 ID2 */
#define CHASSIS_WHEEL3_DIRECTION        ((int8_t)1)  /* 右后 ID3 */
#define CHASSIS_WHEEL4_DIRECTION        ((int8_t)1)  /* 右前 ID4 */

/* 电机的目标量程（转子侧）留一点余量给缩放后的超调 */
#define CHASSIS_MOTOR_SPEED_LIMIT_RAD_S (CHASSIS_MAX_ROTOR_RAD_S + 100.0f)

extern const DjiMotorConfig_t CHASSIS_WHEEL_CONFIG[CHASSIS_WHEEL_COUNT];

#endif /* CHASSIS_CONTROL_CONFIG_H */
