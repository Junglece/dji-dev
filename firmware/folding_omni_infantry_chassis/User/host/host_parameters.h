/* 两项主机通信RAM参数及完整候选校验。 */
#ifndef HOST_PARAMETERS_H
#define HOST_PARAMETERS_H

#include <stdint.h>
#include "tuning_messages.h"

/* 只管理主机链路的两项RAM参数；电机PID和设备配置由各自所有者管理。 */

typedef struct
{
    uint32_t revision;
    uint8_t dirty; /* 活动值是否不同于源码默认值 */
    uint8_t reserved[3];
    uint32_t values[PROTO_PARAM_COUNT];
} HostParametersData_t;

/* 调度器前初始化唯一私有RAM参数；重复初始化返回0。 */
int HostParameters_Init(void);
/* 任务上下文复制完整活动值，不暴露内部存储；未初始化返回0。 */
int HostParameters_Get(HostParametersData_t *out);
/* 复制源码默认值，不改变活动值。 */
void HostParameters_ReadDefaults(HostParametersData_t *out);
/* Host RX为唯一写者：整份校验后覆盖；失败不改原值，rejected为非法槽位+1。 */
int HostParameters_Apply(const uint32_t *values, uint8_t count, uint8_t *rejected);
/* Host RX恢复默认值，revision继续递增。 */
void HostParameters_Reset(void);
/* 从同一活动副本读取一项；未知槽位/未初始化返回0。 */
uint32_t HostParameters_GetU32(ProtoParamId_e id);

#endif
