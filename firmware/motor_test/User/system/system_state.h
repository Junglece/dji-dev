/* 应用阶段及输出许可的私有最新值队列。 */
#ifndef SYSTEM_STATE_H
#define SYSTEM_STATE_H

#include <stdint.h>

/* APP拥有运行阶段；设备和公共通信层不读取本模块。数值保持状态协议兼容。 */
typedef enum
{
    SYSTEM_PHASE_STARTING = 0,
    SYSTEM_PHASE_ACTIVE = 1,
    SYSTEM_PHASE_MAINTENANCE = 2
} SystemPhase_e;

typedef struct
{
    SystemPhase_e phase;
    uint8_t output_enabled; /* 0=本拍必须零输出；1=允许按各台请求计算 */
} SystemState_t;

/* 调度器前创建阶段队列，初值STARTING；只初始化一次。 */
int SystemState_Init(void);
/* 启动控制前切到ACTIVE；维护态不能被重新放行。 */
int SystemState_SetActive(void);
/* OTA入口切到维护态；直到复位都禁止输出。 */
void SystemState_BeginMaintenance(void);
/* 复制阶段并推导输出许可，不暴露存储；未初始化返回0。 */
int SystemState_Get(SystemState_t *out);
/* APP组合点取得本拍开关；未初始化也返回0。 */
int SystemState_OutputAllowed(void);

#endif
