/* 大疆型号、驱动模式、通信约束及内部地址映射；APP统一包含dji_motor.h。 */
#ifndef TRANSPORT_DJI_MOTOR_H
#define TRANSPORT_DJI_MOTOR_H
#include <stdint.h>

/* 容量和反馈年龄约束，不包含任务或额外接收缓存。 */
#define DJI_MOTOR_FEEDBACK_TIMEOUT_US 100000u
#define DJI_MOTOR_MAX_INSTANCES       16u
#define DJI_MOTOR_MAX_CAN_GROUPS      8u
#define DJI_MOTOR_MAX_GROUPS_PER_BUS  4u

/* 型号协议事实；电机 ID、安装方向、减速比由每个实例的配置指定。 */
typedef enum
{
    DJI_MOTOR_M3508_C620 = 0,
    DJI_MOTOR_GM6020 = 1,
    DJI_MOTOR_M2006_C610 = 2,
    DJI_MOTOR_MODEL_COUNT
} DjiMotorModel_e;
typedef enum
{
    DJI_MOTOR_DRIVE_VOLTAGE = 0, /* 命令为电压协议raw，不是V。 */
    DJI_MOTOR_DRIVE_CURRENT = 1  /* 命令为电流协议raw，不是A；须匹配实物电调模式。 */
} DjiMotorDriveMode_e;

/* 返回标准CAN反馈ID、命令组ID、0..3槽位及正数raw幅值上限；只查映射，不收发。 */
int DjiMotorTransport_GetCanAddress(DjiMotorModel_e model, uint8_t esc_id, DjiMotorDriveMode_e drive_mode,
                           uint16_t *rx_id, uint16_t *tx_id, uint8_t *slot, int16_t *limit);
#endif
