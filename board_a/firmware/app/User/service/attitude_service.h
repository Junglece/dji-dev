#ifndef APP_USER_SERVICE_ATTITUDE_SERVICE_H
#define APP_USER_SERVICE_ATTITUDE_SERVICE_H

#include <stdint.h>

#include "bb_attitude.h"

/* 姿态服务（P7.3）：只做"取样本 -> 喂接口 -> 发布"，**不含任何算法常数**。
 * 算法全部在 User/imu_estimator.h 背后；换实现只改一个编译开关（见本文件顶部定义）。
 *
 * 由谁驱动：ImuSampleBB 每发布一次就通知本任务（ImuSampleBB_SetNotifyTask），
 * 任务醒来读**最新快照**，按样本时间戳判断哪一路更新了：
 *   - 陀螺每有新样本就推进一帧（用快照里实测的 dt）；
 *   - 加计只在**它自己也是新样本**时才作为修正量传入，否则传 0 表示"这帧没有新加计"。
 * 这就是 02 §3.1 的"每个新 gyro 按真实 dt 推进，每个新 accel 只融合一次"。
 *
 * 通知会合并：若任务被抢占导致发布多次才醒一次，跳过的是**中间样本**而不是最新值，
 * 所以姿态不落后（只在前一帧基础上少积一点），合并次数记在 coalesced 里。 */

#define ATTITUDE_SERVICE_ESTIMATOR_MAHONY 0u   /* 编译开关：换算法只改这里 */

typedef struct
{
    uint32_t updates;          /* 喂进估计器的帧数 */
    uint32_t accel_fusions;    /* 其中带加计修正的帧数 */
    uint32_t gated_frames;     /* 加计修正被门控削弱的帧数 */
    uint32_t skipped_frames;   /* dt 非法或超过 max_dt 被整帧跳过的帧数 */
    uint32_t resets;           /* 硬复位次数（含上电对齐） */
    uint32_t coalesced;        /* 发布次数 - 消费次数（被通知合并掉的样本数） */
    uint32_t exec_us_max;      /* 单帧最大执行时间（读快照+解算+发布+换算欧拉） */
    uint32_t read_failures;    /* 主题未就绪导致的读失败次数 */
    uint8_t  aligned;          /* 是否已用加计对齐过 */
    uint8_t  estimator_id;     /* 0=mahony */
    uint8_t  reserved[2];
} AttitudeServiceDiag_t;

/* 在 MX_FREERTOS_Init() 的 USER CODE RTOS_THREADS 区调用一次。 */
int AttitudeService_CreateTask(void);

void AttitudeService_GetDiagnostics(AttitudeServiceDiag_t *out);

/* IMU 任务的栈水位做法一致：读取时才向 FreeRTOS 取。任务未创建时返回 0。 */
uint32_t AttitudeService_GetStackFreeWords(void);

/* 估计器自检（P7.3 的 7 项单元测试）在**设备内**跑，因为本仓库还没有主机侧编译方式。
 * 返回 7 位掩码：BIT0..BIT6 依次对应 02/03 文档里列出的七条判据，全 1 表示全过。
 * 会打扰在线姿态（自检结束会重新 init + 用最近一帧加计重新对齐）。 */
uint32_t AttitudeService_RunEstimatorSelfTest(float quat_a[4], float quat_b[4]);

#endif /* APP_USER_SERVICE_ATTITUDE_SERVICE_H */
