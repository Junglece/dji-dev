/* 注入式静态变量目录、单次读取与RAM写入校验。 */
#ifndef HOST_DEBUG_H
#define HOST_DEBUG_H
#include "debug_messages.h"
#include "frame.h"

typedef struct
{
    ProtoDebugDescriptor_t descriptor;
    int (*write)(uint32_t bits); /* 0=拒绝，1=已由原所有者校验并生效；RO 为0 */
} HostDebugExport_t;

/* APP 组合点在调度器前注入编译期 const 表与取样函数，不注册运行时变量。 */
typedef uint64_t (*HostDebugCapture_t)(uint32_t now_us, uint32_t *bits);
/* 校验静态目录并绑定APP取样函数；不创建任务或业务存储。 */
int HostDebug_Init(const HostDebugExport_t *exports, uint16_t count, HostDebugCapture_t capture);
/* Host RX处理目录和单值读写请求；返回协议状态，写入交给条目的owner接口。 */
uint8_t HostDebug_Request(const ProtoFrame_t *frame, uint8_t *payload,
                          uint16_t *length, uint32_t *value);
#endif
