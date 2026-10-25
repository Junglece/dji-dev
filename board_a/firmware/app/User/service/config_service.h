#ifndef APP_USER_SERVICE_CONFIG_SERVICE_H
#define APP_USER_SERVICE_CONFIG_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#include "bb_config.h"
#include "tuning_messages.h"

/* RAM 参数服务（P5.3）。
 *
 * 一份存储：源码默认值只读表在常量区，活动值只有 RAM 里这一份。
 * 两条读路径读的是同一份存储，不是两份真源：
 *   ConfigBB_ReadLatest  带 guard 的一致读整份快照（内含 256B 暂存），用于协议应答；
 *   ConfigService_GetU32 临界区取单个值、无暂存，用于每周期都要读的热路径
 *                        （与 SystemService_OutputAllowed() 是同一类取法）。
 *
 * 修改语义：Apply() 先完整校验**整个候选**，全部合法才整份替换并原子发布；
 * 任何一项非法就整份拒绝、活动值不变。参数只写 RAM，本模块不调用任何 Flash API。
 */
void ConfigService_Init(void);   /* 源码默认值 -> RAM 活动值 + 首次发布；须在 Blackboard_InitAll 之后 */

/* 读源码默认值（只读常量表，不进 Blackboard）。 */
void ConfigService_ReadDefaults(ConfigData_t *out);

/* 应用完整候选：count 必须等于 PROTO_PARAM_COUNT。
 * 返回 1 表示已生效；返回 0 表示整份被拒，*rejected = 0 表示长度/个数不符，
 * 否则是第一个非法槽位 + 1。 */
int ConfigService_Apply(const uint32_t *values, uint8_t count, uint8_t *rejected);

/* 把源码默认值恢复到 RAM 活动值（revision 继续递增，便于消费方发现变化）。 */
void ConfigService_Reset(void);

/* 热路径取单个参数；槽位越界返回 0。 */
uint32_t ConfigService_GetU32(ProtoParamId_e id);

#endif /* APP_USER_SERVICE_CONFIG_SERVICE_H */
