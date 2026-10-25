#ifndef APP_USER_IMU_ESTIMATOR_H
#define APP_USER_IMU_ESTIMATOR_H

#include <stdint.h>

/* 姿态估计算法契约（P7.3）。这是**唯一算法入口**：换算法 = 换实现文件 + 一个编译开关，
 * 其它模块一行不改；姿态服务里不得出现任何算法常数。
 *
 * 全部 SI：acc m/s^2、gyr rad/s、dt s；四元数 body->world，顺序 WXYZ。
 * 实现必须**纯数学**：不 include HAL、FreeRTOS、Blackboard 或协议头。
 * 它只回答"给我加速度和角速度，姿态是什么"，不发布、不读硬件、不分配内存。 */

#define IMU_ESTIMATOR_FLAG_VALID  (1u << 0)   /* 姿态可用（至少成功对齐过一次） */
#define IMU_ESTIMATOR_FLAG_GATED  (1u << 1)   /* 本帧加计修正被门控削弱 */
#define IMU_ESTIMATOR_FLAG_RESET  (1u << 2)   /* 本帧刚刚发生硬复位 */

typedef struct
{
    /* 用**实测**陀螺周期初始化（VQF 必须；Mahony 只记下来）。返回 1 成功。 */
    uint8_t (*init)(float gyro_ts_s);

    /* 用加速度计把姿态对齐到重力（上电、或数据空洞恢复后调用）。 */
    void    (*reset_from_accel)(const float acc_mps2[3]);

    /* 喂一帧。dt_s 是该帧真实间隔；VQF 实现忽略它、用 init 的固定周期。 */
    void    (*update)(const float acc_mps2[3], const float gyr_radps[3], float dt_s);

    /* 取姿态（四元数 [w,x,y,z]，body->world）。 */
    void    (*get_quat)(float q[4]);

    /* 状态位：IMU_ESTIMATOR_FLAG_*。 */
    uint8_t (*get_flags)(void);

    const char *name;   /* "mahony" / "vqf"，用于日志与主机显示 */
} ImuEstimator_t;

/* 主实现。 */
const ImuEstimator_t *ImuEstimator_Get(void);

/* BOTH 台架构建时非空，正常固件返回 0（P7.5 才填）。 */
const ImuEstimator_t *ImuEstimator_GetSecondary(void);

#endif /* APP_USER_IMU_ESTIMATOR_H */
