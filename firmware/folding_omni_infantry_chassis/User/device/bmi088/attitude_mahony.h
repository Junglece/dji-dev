/* 无HAL/RTOS依赖的六轴姿态、安装变换与固定零偏处理。 */
#ifndef ATTITUDE_MAHONY_H
#define ATTITUDE_MAHONY_H

#include <stdint.h>

#define MAHONY_FLAG_VALID 1u
#define MAHONY_FLAG_GATED 2u
#define MAHONY_FLAG_INITIAL_ALIGNMENT 4u

typedef struct
{
    float sensor_to_body[3][3]; /* 正交右手安装旋转；Z向下，水平参考由配置约定。 */
    float tau_acc_s;
    float gate_lo_mps2;
    float gate_hi_mps2;
    float max_dt_s;
} MahonyConfig_t;

typedef struct
{
    float quaternion_wxyz[4];
    float gyro_body_rad_s[3]; /* 本轮扣零偏并安装变换后的角速度，供同参考系控制使用。 */
    uint8_t flags;
} MahonyState_t;

/* 清空算法历史；状态显式归调用者所有。 */
void Mahony_Init(MahonyState_t *state);
/* 芯片轴 SI 输入→扣固定陀螺零偏→安装映射→六轴姿态；不改输入，成功返回1。 */
int Mahony_Update(MahonyState_t *state, const MahonyConfig_t *config, const float gyro_sensor_rad_s[3],
                  const float accel_sensor_mps2[3], const float gyro_bias_rad_s[3], float dt_s);
/* WXYZ 四元数转 ZYX 欧拉角(rad)，输出顺序 roll/pitch/yaw。 */
void Quaternion_ToEuler(const float quaternion_wxyz[4], float euler_rad[3]);

#endif
