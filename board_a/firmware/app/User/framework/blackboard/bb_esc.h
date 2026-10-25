#ifndef APP_USER_FRAMEWORK_BLACKBOARD_BB_ESC_H
#define APP_USER_FRAMEWORK_BLACKBOARD_BB_ESC_H

#include <stdbool.h>
#include <stdint.h>

#include "bb_snapshot_core.h"
#include "esc_messages.h"

/* 电调输出主题：EscStateBB
 * 唯一生产者：Esc Service（1 kHz 控制拍）。
 * 内容 = 8 路目标/实际脉宽 + 链路计数 + online/相位；主机 0x52 与调试读它。
 * 它只表达"输出级当前是什么"，不能拿来当动力授权（授权只在 SystemService_OutputAllowed）。 */

typedef struct
{
    BlackboardMeta_t    meta;   /* 必须是首成员（16B 公共元数据） */
    EscStatusSnapshot_t data;
} EscStateSnapshot_t;

void EscStateBB_Init(void);

/* 发布一整份快照（meta 由本函数填）。只有 Esc Service 可调用。 */
void EscStateBB_Publish(const EscStatusSnapshot_t *data);

/* 一致读取。失败时 snapshot 保持原样不变。 */
bool EscStateBB_ReadLatest(EscStateSnapshot_t *snapshot);

uint32_t EscStateBB_GetReadRetries(void);

#endif /* APP_USER_FRAMEWORK_BLACKBOARD_BB_ESC_H */
