#ifndef APP_USER_FRAMEWORK_BLACKBOARD_BB_SYSTEM_H
#define APP_USER_FRAMEWORK_BLACKBOARD_BB_SYSTEM_H

#include <stdbool.h>
#include <stdint.h>

#include "bb_snapshot_core.h"

/* 系统生命周期主题：SystemLifecycleBB
 * 唯一生产者：System Service。首批消费者：P6 的执行器输出门、后续诊断与主机。
 *
 * 它只表达"现在处于什么相位、允不允许输出"，不表达"为什么"——原因归诊断，
 * 不往这里塞；生命周期主题不包含任何运行时身份字段。 */

typedef enum
{
    SYSTEM_PHASE_STARTING = 0,   /* 启动责任链正在分阶段放行，禁止输出 */
    SYSTEM_PHASE_ACTIVE,         /* 业务已放行 */
    SYSTEM_PHASE_MAINTENANCE     /* 维护模式：禁止普通控制输出 */
} SystemPhase_e;

/* 每个主题至少定义 *_VALID_BASIC，其余按字段组定义（数据字典 §1.3）。 */
typedef enum
{
    SYSTEM_LIFECYCLE_VALID_BASIC = (1u << 0)
} SystemLifecycleValidMask_e;

typedef struct
{
    SystemPhase_e phase;
    uint8_t       control_output_allowed;   /* 0/1：唯一裁决结果 */
    uint8_t       reserved[2];              /* 固定 0 */
} SystemLifecycleData_t;

typedef struct
{
    BlackboardMeta_t      meta;   /* 必须是首成员（16B 公共元数据） */
    SystemLifecycleData_t data;
} SystemLifecycleSnapshot_t;

void SystemLifecycleBB_Init(void);

/* 发布一整份快照：meta 由本函数填（发布时间取 Timebase，sequence 自增）。
 * 只有 System Service 可调用。 */
void SystemLifecycleBB_Publish(const SystemLifecycleData_t *data, uint32_t valid_mask);

/* 一致读取。失败时 snapshot 保持原样不变，调用方继续用自己上一份。 */
bool SystemLifecycleBB_ReadLatest(SystemLifecycleSnapshot_t *snapshot);

/* 诊断：本主题读取撞上"正在发布"的累计次数。 */
uint32_t SystemLifecycleBB_GetReadRetries(void);

#endif /* APP_USER_FRAMEWORK_BLACKBOARD_BB_SYSTEM_H */
