#ifndef APP_USER_FRAMEWORK_BLACKBOARD_BB_CONFIG_H
#define APP_USER_FRAMEWORK_BLACKBOARD_BB_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#include "bb_snapshot_core.h"
#include "tuning_messages.h"

/* 参数主题：ConfigBB
 * 唯一生产者：Config Service。当前消费者：调参/状态应答路径。
 *
 * 它只表达"当前 RAM 活动参数是什么"。参数不落 Flash：没有持久化、没有迁移，
 * 复位后回到 config_service.c 里的源码默认值表。 */

typedef struct
{
    uint32_t revision;                /* 成功修改次数；复位后从 0 开始 */
    uint8_t  dirty;                   /* 0/1：与源码默认值是否有差异 */
    uint8_t  reserved[3];             /* 固定 0 */
    uint32_t values[PROTO_PARAM_COUNT];
} ConfigData_t;

typedef struct
{
    BlackboardMeta_t meta;   /* 必须是首成员（16B 公共元数据） */
    ConfigData_t     data;
} ConfigSnapshot_t;

void ConfigBB_Init(void);

/* 发布一整份快照（meta 由本函数填）。只有 Config Service 可调用。 */
void ConfigBB_Publish(const ConfigData_t *data);

/* 一致读取。失败时 snapshot 保持原样不变。 */
bool ConfigBB_ReadLatest(ConfigSnapshot_t *snapshot);

uint32_t ConfigBB_GetReadRetries(void);

#endif /* APP_USER_FRAMEWORK_BLACKBOARD_BB_CONFIG_H */
