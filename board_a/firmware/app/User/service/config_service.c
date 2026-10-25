#include "config_service.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

/* 按协议槽位引用 tuning_messages.h 的默认值与合法区间（单一真源，上位机项目自检读同一组宏）。
 * 区间是参数保护，不是"多加一层校验"：每个参数的消费者都按语义直接使用它，
 * 越界值必须在这里就被挡住，而不是留给消费者做防御。 */
typedef struct
{
    uint32_t default_value;
    uint32_t min_value;
    uint32_t max_value;
} ConfigParamSpec_t;

static const ConfigParamSpec_t s_specs[PROTO_PARAM_COUNT] =
{
    /* HOST_FRAME_TIMEOUT_MS  */ { PROTO_HOST_FRAME_TIMEOUT_DEFAULT_MS,
                                   PROTO_HOST_FRAME_TIMEOUT_MIN_MS,
                                   PROTO_HOST_FRAME_TIMEOUT_MAX_MS },
    /* UART_TX_SUBMIT_WAIT_MS */ { PROTO_UART_TX_WAIT_DEFAULT_MS,
                                   PROTO_UART_TX_WAIT_MIN_MS,
                                   PROTO_UART_TX_WAIT_MAX_MS },
    /* ESC_TIMEOUT_MS         */ { PROTO_ESC_TIMEOUT_DEFAULT_MS,
                                   PROTO_ESC_TIMEOUT_MIN_MS,
                                   PROTO_ESC_TIMEOUT_MAX_MS },
    /* ESC_PULSE_MIN_US       */ { PROTO_ESC_PULSE_MIN_DEFAULT_US,
                                   PROTO_ESC_PULSE_MIN_MIN_US,
                                   PROTO_ESC_PULSE_MIN_MAX_US },
    /* ESC_PULSE_ZERO_US      */ { PROTO_ESC_PULSE_ZERO_DEFAULT_US,
                                   PROTO_ESC_PULSE_ZERO_MIN_US,
                                   PROTO_ESC_PULSE_ZERO_MAX_US },
    /* ESC_PULSE_MAX_US       */ { PROTO_ESC_PULSE_MAX_DEFAULT_US,
                                   PROTO_ESC_PULSE_MAX_MIN_US,
                                   PROTO_ESC_PULSE_MAX_MAX_US }
};

/* 槽位表长度必须和协议枚举一致：漏加一行会让某个参数永远取不到默认值。 */
typedef char Config_SpecCountCheck
    [((sizeof(s_specs) / sizeof(s_specs[0])) == (uint32_t)PROTO_PARAM_COUNT) ? 1 : -1];

static ConfigData_t s_active;

static void ConfigService_BuildDefaults(ConfigData_t *out)
{
    uint8_t index;

    (void)memset(out, 0, sizeof(*out));
    for (index = 0u; index < (uint8_t)PROTO_PARAM_COUNT; ++index)
    {
        out->values[index] = s_specs[index].default_value;
    }
    out->revision = 0u;
    out->dirty    = 0u;
}

static uint8_t ConfigService_IsDirty(const ConfigData_t *data)
{
    uint8_t index;

    for (index = 0u; index < (uint8_t)PROTO_PARAM_COUNT; ++index)
    {
        if (data->values[index] != s_specs[index].default_value)
        {
            return 1u;
        }
    }
    return 0u;
}

void ConfigService_Init(void)
{
    ConfigService_BuildDefaults(&s_active);
    ConfigBB_Publish(&s_active);
}

void ConfigService_ReadDefaults(ConfigData_t *out)
{
    if (out != 0)
    {
        ConfigService_BuildDefaults(out);
    }
}

int ConfigService_Apply(const uint32_t *values, uint8_t count, uint8_t *rejected)
{
    ConfigData_t candidate;
    uint8_t      index;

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
        if ((values[index] < s_specs[index].min_value) ||
            (values[index] > s_specs[index].max_value))
        {
            if (rejected != 0)
            {
                *rejected = (uint8_t)(index + 1u);
            }
            return 0;   /* 整份拒绝：不留下"只改了前几项"的中间态 */
        }
    }

    candidate = s_active;
    for (index = 0u; index < count; ++index)
    {
        candidate.values[index] = values[index];
    }
    candidate.revision = s_active.revision + 1u;   /* 版本号继续递增：数值回退也算一次修改 */
    candidate.dirty    = ConfigService_IsDirty(&candidate);

    taskENTER_CRITICAL();
    s_active = candidate;
    taskEXIT_CRITICAL();

    ConfigBB_Publish(&s_active);   /* 唯一写者就是本任务，发布不并发 */
    return 1;
}

void ConfigService_Reset(void)
{
    ConfigData_t defaults;

    ConfigService_BuildDefaults(&defaults);
    taskENTER_CRITICAL();
    defaults.revision = s_active.revision + 1u;
    s_active = defaults;
    taskEXIT_CRITICAL();

    ConfigBB_Publish(&s_active);
}

uint32_t ConfigService_GetU32(ProtoParamId_e id)
{
    uint32_t value = 0u;

    if ((uint8_t)id < (uint8_t)PROTO_PARAM_COUNT)
    {
        taskENTER_CRITICAL();
        value = s_active.values[id];
        taskEXIT_CRITICAL();
    }
    return value;
}
