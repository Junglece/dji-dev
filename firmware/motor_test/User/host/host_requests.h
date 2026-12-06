/* 完整主机请求的同步分派，通过公开API调用APP/设备。 */
#ifndef HOST_REQUESTS_H
#define HOST_REQUESTS_H

#include "frame.h"

/* 分类只用于host_link的既有诊断计数；不是业务阶段或新状态机。 */
typedef enum
{
    HOST_REQUEST_HANDLED = 0,
    HOST_REQUEST_RESPONSE_IGNORED,
    HOST_REQUEST_OTA_REJECTED,
    HOST_REQUEST_UNKNOWN
} HostRequestResult_e;

/* 在接收任务中同步处理完整帧，调用所有者公开API并经host_tx应答。帧指针仅在本次调用有效。 */
HostRequestResult_e HostRequests_Handle(const ProtoFrame_t *frame);

#endif /* HOST_REQUESTS_H */
