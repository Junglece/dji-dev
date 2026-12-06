/* 测试APP仅导出只读uptime目录；电机PID/目标通过专用测试协议访问Service。 */
#include "host_debug_exports.h"
#include "host_debug.h"
#include "system_timebase_1mhz.h"

static const HostDebugExport_t s_exports[] = {
    {{0x0010u, PROTO_DEBUG_U32, 0u, 0u, 0u, 0u, "system.uptime", "ms"}, 0}
};
/* 只读采集，不触发设备处理。 */
static uint64_t Capture(uint32_t now_us, uint32_t *bits)
{
    (void)now_us;
    bits[0] = SystemTimebase_NowMs();
    return 1u;
}
/* 调度器前建立本APP目录。 */
int HostDebugExports_Init(void)
{
    return HostDebug_Init(s_exports, 1u, Capture);
}
