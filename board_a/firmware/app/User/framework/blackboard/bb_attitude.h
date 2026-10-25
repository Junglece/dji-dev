#ifndef APP_USER_FRAMEWORK_BLACKBOARD_BB_ATTITUDE_H
#define APP_USER_FRAMEWORK_BLACKBOARD_BB_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

#include "bb_snapshot_core.h"

/* 姿态主题：AttitudeBB（P7.3）
 * 唯一生产者：attitude_service。消费者：云台控制（后续）、主机读回、调试。
 *
 * 样本时间戳 = **本帧姿态对应的陀螺采样时刻**，不是发布时间：
 * 消费方算"姿态年龄"必须用它，算 dt 也只能用它。 */

#define ATTITUDE_VALID_BASIC  (1u << 0)   /* 四元数与欧拉已写入 */
#define ATTITUDE_VALID_ALIGNED (1u << 1)  /* 至少成功用加计对齐过一次 */

typedef struct
{
    uint32_t sample_ts_us;    /* 本帧姿态对应的陀螺采样时刻（Timebase，32 位约 71.6 分钟回绕） */
    float    quat_wxyz[4];    /* body -> world（X 前 / Y 右 / Z 下） */
    float    euler_rad[3];    /* roll, pitch, yaw；yaw 无绝对基准（无磁力计） */
    uint8_t  estimator;       /* 0=mahony（P7.5 起可能为 1=vqf） */
    uint8_t  flags;           /* ImuEstimator 的 flags 原样转发 */
    uint8_t  reserved[2];     /* 固定 0 */
} AttitudeData_t;

typedef struct
{
    BlackboardMeta_t meta;   /* 必须是首成员（16B 公共元数据） */
    AttitudeData_t   data;
} AttitudeSnapshot_t;

void AttitudeBB_Init(void);
void AttitudeBB_Publish(const AttitudeData_t *data, uint32_t valid_mask);
bool AttitudeBB_ReadLatest(AttitudeSnapshot_t *snapshot);
uint32_t AttitudeBB_GetReadRetries(void);

#endif /* APP_USER_FRAMEWORK_BLACKBOARD_BB_ATTITUDE_H */
