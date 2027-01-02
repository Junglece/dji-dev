/* 两项主机通信RAM参数及完整候选校验。 */
#include "host_parameters.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

/* 通信参数的默认值与区间来自tuning_messages.h；完整候选通过校验后才发布到RAM。 */
typedef struct
{
    uint32_t default_value;
    uint32_t min_value;
    uint32_t max_value;
} HostParametersParamSpec_t;

static const HostParametersParamSpec_t s_parameter_specs[] =
{
    /* HOST_FRAME_TIMEOUT_MS  */ { PROTO_HOST_FRAME_TIMEOUT_DEFAULT_MS,
                                   PROTO_HOST_FRAME_TIMEOUT_MIN_MS,
                                   PROTO_HOST_FRAME_TIMEOUT_MAX_MS },
    /* UART_TX_SUBMIT_WAIT_MS */ { PROTO_UART_TX_WAIT_DEFAULT_MS,
                                   PROTO_UART_TX_WAIT_MIN_MS,
                                   PROTO_UART_TX_WAIT_MAX_MS }
};

/* 由初始化项推导实际表长，避免漏项被数组自动补零掩盖。 */
typedef char HostParameters_SpecCountCheck
    [((sizeof(s_parameter_specs) / sizeof(s_parameter_specs[0])) == (uint32_t)PROTO_PARAM_COUNT) ? 1 : -1];

HostParametersData_t g_host_parameters;
static uint8_t s_parameters_initialized;

/* 复制源码默认值，不改变活动参数或版本。 */
void HostParameters_ReadDefaults(HostParametersData_t *out)
{
    uint8_t index;
    if (!out) return;
    (void)memset(out, 0, sizeof(*out));
    for (index = 0u; index < (uint8_t)PROTO_PARAM_COUNT; ++index)
    {
        out->values[index] = s_parameter_specs[index].default_value;
    }
}

/* 初始化唯一活动配置存储。 */
int HostParameters_Init(void)
{
    if (s_parameters_initialized) return 0;
    HostParameters_ReadDefaults(&g_host_parameters);
    s_parameters_initialized = 1u;
    return 1;
}

/* 任务上下文读取完整副本，临界区避免读到部分更新。 */
int HostParameters_Get(HostParametersData_t *out)
{
    if (!s_parameters_initialized || !out) return 0;
    taskENTER_CRITICAL();
    *out = g_host_parameters;
    taskEXIT_CRITICAL();
    return 1;
}

/* 校验全部字段后一次生效；调用者只有Host RX任务。 */
int HostParameters_Apply(const uint32_t *values, uint8_t count, uint8_t *rejected)
{
    uint8_t index, dirty = 0u;

    if (rejected != 0)
    {
        *rejected = 0u;
    }
    if ((values == 0) || (count != (uint8_t)PROTO_PARAM_COUNT))
    {
        return 0;
    }

    for (index = 0u; index < count; ++index)
    {
        if ((values[index] < s_parameter_specs[index].min_value) ||
            (values[index] > s_parameter_specs[index].max_value))
        {
            if (rejected != 0)
            {
                *rejected = (uint8_t)(index + 1u);
            }
            return 0;   /* 整份拒绝：不留下"只改了前几项"的中间态 */
        }
        if (values[index] != s_parameter_specs[index].default_value)
            dirty = 1u;
    }

    if (!s_parameters_initialized) return 0;
    taskENTER_CRITICAL();
    (void)memcpy(g_host_parameters.values, values, sizeof(g_host_parameters.values));
    g_host_parameters.revision += 1u; /* 数值回退也算一次修改。 */
    g_host_parameters.dirty = dirty;
    taskEXIT_CRITICAL();
    return 1;
}

/* 恢复默认值，不重置版本计数。 */
void HostParameters_Reset(void)
{
    HostParametersData_t defaults;
    if (!s_parameters_initialized) return;
    HostParameters_ReadDefaults(&defaults);
    taskENTER_CRITICAL();
    defaults.revision = g_host_parameters.revision + 1u;
    g_host_parameters = defaults;
    taskEXIT_CRITICAL();
}

/* 单项读和整份读取使用同一份活动参数。 */
uint32_t HostParameters_GetU32(ProtoParamId_e id)
{
    HostParametersData_t current;
    if ((uint32_t)id >= (uint32_t)PROTO_PARAM_COUNT || !HostParameters_Get(&current))
        return 0u;
    return current.values[id];
}
