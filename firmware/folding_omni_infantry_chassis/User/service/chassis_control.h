/* 四轮本体速度逆解、统一缩放和逐轮控制组合。 */
#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include <stdint.h>
#include "device/dji_motor/dji_motor.h"

/* ===== 几何、速度、功率默认值与安装方向 ===== */
/* 底盘几何、限速和控制增益是开发初值，须按实际机构测量和整定；不作为整车验收参数。 */

#define CHASSIS_WHEEL_COUNT             4u

#define CHASSIS_TRANSLATION_GAIN        0.8f       /* 平移命令比例 */
#define CHASSIS_TRANSLATION_MAX_M_S     3.0f       /* 增益后、逆解前的车身平移合速度上限。 */
#define CHASSIS_WZ_GAIN                 1.0f       /* 旋转命令比例 */
#define CHASSIS_WZ_ACCEL_RAD_S2         30.0f      /* Wz斜坡加速度；不随最高速度一起变大。 */
#define CHASSIS_WZ_MAX_RAD_S            12.566371f /* 2圈/s，人工小陀螺目标范围。 */

#define CHASSIS_WHEEL_RADIUS_M          0.06f      /* 轮径120mm */
#define CHASSIS_ROTATION_RADIUS_M       0.175f     /* 对称轮轴心距350mm的一半，切向驱动 */
#define CHASSIS_GEAR_RATIO              19.0f      /* 实车确认1:19，仅本层换算。 */
#define CHASSIS_MAX_ROTOR_RAD_S         800.0f     /* 转子目标上限；超限四轮同比缩放。 */
#define CHASSIS_CMD_TIMEOUT_MS          100u       /* 运动命令年龄上限 */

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


/* 本体逆解→轮速同比缩放→四台PID→组功率处理，不创建任务或重复旋转坐标。 */

/* 活动功率预算：W；enabled仅决定是否应用模型缩放。 */
typedef struct
{
    float limit_w;
    uint8_t enabled;
} ChassisPowerConfig_t;

/* 底盘运动和功率结果；不混入RobotLink的通信状态。 */
typedef struct
{
    float target_rotor_rad_s[4];   /* 逆解+缩放后的目标（转子侧） */
    float applied_wz_rad_s;        /* 经过斜坡的 Wz */
    float scale;                   /* 统一缩放系数，1.0 = 未缩放 */
    float age_ms;                  /* 命令年龄 */
    uint32_t steps, active_steps;
    uint32_t zero_cmd_timeout, zero_cmd_flag, zero_cmd_invalid, zero_cmd_gate;
    uint8_t enabled;
    DjiMotorPowerResult_t power;
} ChassisControlDiag_t;

/* 单个电机的只读视图，供遥测使用；index: 0=左前 1=左后 2=右后 3=右前。 */
typedef struct
{
    float target_rotor_rad_s;
    float meas_speed_rad_s;
    float command_raw;
    float requested_command_raw; /* 组功率缩放前的PID请求。 */
    float temperature_c;
    uint32_t feedback_reads; /* 成功解析调用次数，包含重复读取。 */
    uint8_t online;
    uint8_t feedback_valid;
    uint8_t temperature_valid;
} ChassisMotorView_t;

/* ===== 公开初始化、控制与观测/调参接口 ===== */
/* 调度器启动前调用：初始化 4 个 M3508 并建立 CAN 命令组。返回 0 = 成功。 */
int ChassisControl_Init(void);

/* RobotLink_Receive之后每拍调用；只读命令副本，output_allowed来自System。 */
void ChassisControl_Step(uint32_t now_us, uint32_t dt_us, int output_allowed);

/* After all motion calculations, submit once and retain the power result for GetDiag. */
void ChassisControl_Submit(int output_allowed);

/* 复制底盘运动和功率诊断；通信命令及接收统计通过RobotLink读取。 */
void ChassisControl_GetDiag(ChassisControlDiag_t *out);

/* 只修改功率预算或启用位，不改变电机目标/PID/APP输出权限；非法值不写入。 */
int ChassisControl_SetPowerLimit(float limit_w);
int ChassisControl_SetPowerLimitEnabled(int enabled);
/* 复制同一份活动RAM配置。 */
void ChassisControl_GetPowerConfig(ChassisPowerConfig_t *out);

/* 初始化结果：0成功，-1电机实例失败，-2命令组失败，-99未调用；失败只禁用电机控制。 */
int ChassisControl_InitResult(void);

/* 按轮序复制反馈、目标和输出；不暴露电机实例。 */
int ChassisControl_GetMotorView(uint8_t index, ChassisMotorView_t *out);

#endif /* CHASSIS_CONTROL_H */
