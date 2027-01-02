/* 注入式静态变量目录、单次读取与RAM写入校验。 */
#include "host_debug.h"
#include "protocol_ids.h"
#include "system_timebase_1mhz.h"

static const HostDebugExport_t *s_debug_catalog;
static uint16_t s_debug_catalog_count;
static HostDebugCapture_t s_debug_capture;

/* 将稳定变量ID查成静态目录索引，未知ID返回-1。 */
static int HostDebug_FindIndex(uint16_t id)
{
    uint16_t i;
    for (i = 0u; i < s_debug_catalog_count; ++i)
    {
        if (s_debug_catalog[i].descriptor.id == id) { return (int)i; }
    }
    return -1;
}

/* 校验目录后保存只读表和取样入口，不复制业务变量。 */
int HostDebug_Init(const HostDebugExport_t *exports, uint16_t count, HostDebugCapture_t capture)
{
    uint16_t i, j;
    if ((exports == 0) || (capture == 0) || (count == 0u) ||
        (count > PROTO_DEBUG_MAX_EXPORTS)) { return 0; }
    for (i = 0u; i < count; ++i)
    {
        const ProtoDebugDescriptor_t *d = &exports[i].descriptor;
        if ((d->id == 0u) || (d->type < PROTO_DEBUG_F32) || (d->type > PROTO_DEBUG_BOOL) ||
            (d->access > PROTO_DEBUG_READ_WRITE) || (d->name[0] == '\0') ||
            (d->name[31] != '\0') || (d->unit[11] != '\0') ||
            ((d->access == PROTO_DEBUG_READ_WRITE) != (exports[i].write != 0))) { return 0; }
        for (j = 0u; j < i; ++j)
        {
            if (exports[j].descriptor.id == d->id) { return 0; }
        }
    }
    s_debug_catalog = exports;
    s_debug_catalog_count = count;
    s_debug_capture = capture;
    return 1;
}

/* 处理一帧调试请求，生成响应payload；可写值只通过owner修改。 */
uint8_t HostDebug_Request(const ProtoFrame_t *frame, uint8_t *payload,
                          uint16_t *length, uint32_t *value)
{
    uint16_t variable_id;
    int export_index;
    uint32_t bits[PROTO_DEBUG_MAX_EXPORTS];
    uint64_t valid;
    *length = 0u;
    *value = 0u;
    if (frame->msg_id != PROTO_MSG_DEBUG_CATALOG && frame->msg_id != PROTO_MSG_DEBUG_READ &&
        frame->msg_id != PROTO_MSG_DEBUG_WRITE) { return PROTO_STATUS_ERR_MSG_ID; }
    if (s_debug_capture == 0) { return PROTO_STATUS_ERR_STATE; }
    if (frame->msg_id == PROTO_MSG_DEBUG_CATALOG)
    {
        uint16_t catalog_index;
        if (frame->length != 4u) { return PROTO_STATUS_ERR_LENGTH; }
        catalog_index = Bytes_GetU16(frame->payload);
        if ((Bytes_GetU16(&frame->payload[2]) != 0u) || (catalog_index >= s_debug_catalog_count))
        { return PROTO_STATUS_ERR_PARAM; }
        *length = ProtoDebug_EncodeDescriptor(payload, s_debug_catalog_count, catalog_index, &s_debug_catalog[catalog_index].descriptor);
        return PROTO_STATUS_OK;
    }
    if ((frame->length != ((frame->msg_id == PROTO_MSG_DEBUG_WRITE) ? 8u : 4u)))
    { return PROTO_STATUS_ERR_LENGTH; }
    variable_id = Bytes_GetU16(frame->payload);
    export_index = HostDebug_FindIndex(variable_id);
    if (export_index < 0) { return PROTO_STATUS_ERR_PARAM; }
    if (frame->msg_id == PROTO_MSG_DEBUG_WRITE)
    {
        const HostDebugExport_t *item = &s_debug_catalog[export_index];
        if ((frame->payload[3] != 0u) || (frame->payload[2] != item->descriptor.type) ||
            (item->write == 0) || (item->write(Bytes_GetU32(&frame->payload[4])) == 0))
        { return PROTO_STATUS_ERR_PARAM; }
    }
    else if (Bytes_GetU16(&frame->payload[2]) != 0u) { return PROTO_STATUS_ERR_PARAM; }
    valid = s_debug_capture(SystemTimebase_NowUs(), bits);
    Bytes_PutU16(payload, variable_id);
    payload[2] = s_debug_catalog[export_index].descriptor.type;
    payload[3] = (uint8_t)((valid >> export_index) & 1u);
    Bytes_PutU32(&payload[4], bits[export_index]);
    *length = PROTO_DEBUG_VALUE_BYTES;
    return PROTO_STATUS_OK;
}
