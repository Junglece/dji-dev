/* 注入式静态变量目录、RAM写入校验及选定变量流。 */
#include "host_debug.h"
#include "host_tx.h"
#include "protocol_ids.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "task.h"

static const HostDebugExport_t *s_debug_catalog;
static uint16_t s_debug_catalog_count;
static HostDebugCapture_t s_debug_capture;
static ProtoDebugStream_t s_stream;
static uint8_t s_stream_indices[PROTO_DEBUG_MAX_CHANNELS];
static uint32_t s_stream_start_us;
static uint32_t s_stream_next_us;
static uint16_t s_stream_sequence;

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
    (void)memset(&s_stream, 0, sizeof(s_stream));
    return 1;
}

/* 关闭现有流；Host RX更新与控制拍读取之间使用短临界区。 */
void HostDebug_Stop(void)
{
    taskENTER_CRITICAL();
    s_stream.op = 0u;
    taskEXIT_CRITICAL();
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
    if (frame->msg_id == PROTO_MSG_DEBUG_STREAM)
    {
        ProtoDebugStream_t request;
        uint8_t indices[PROTO_DEBUG_MAX_CHANNELS];
        uint8_t i, j;
        if (ProtoDebug_DecodeStream(frame->payload, frame->length, &request) == 0)
        { return PROTO_STATUS_ERR_PARAM; }
        /* 停流不依赖目录，也不要求曾经开始过遥测。 */
        if (request.op == 0u)
        {
            HostDebug_Stop();
            return PROTO_STATUS_OK;
        }
        if (s_debug_capture == 0) { return PROTO_STATUS_ERR_STATE; }
        for (i = 0u; i < request.count; ++i)
        {
            export_index = HostDebug_FindIndex(request.ids[i]);
            if (export_index < 0) { return PROTO_STATUS_ERR_PARAM; }
            indices[i] = (uint8_t)export_index;
            for (j = 0u; j < i; ++j)
            {
                if (indices[i] == indices[j]) { return PROTO_STATUS_ERR_PARAM; }
            }
        }
        taskENTER_CRITICAL();
        s_stream = request;
        (void)memcpy(s_stream_indices, indices, request.count);
        s_stream_start_us = SystemTimebase_NowUs();
        s_stream_next_us = s_stream_start_us;
        s_stream_sequence = 0u;
        taskEXIT_CRITICAL();
        *value = request.token;
        return PROTO_STATUS_OK;
    }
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

/* 控制拍按所选频率取样、编码并非阻塞提交；UART任务负责实际发送。 */
void HostDebug_TelemetryStep(uint32_t now_us)
{
    uint8_t payload[PROTO_DEBUG_SAMPLE_BASE_BYTES + 4u * PROTO_DEBUG_MAX_CHANNELS];
    uint32_t bits[PROTO_DEBUG_MAX_EXPORTS];
    uint64_t valid;
    uint32_t period;
    uint16_t mask = 0u;
    uint8_t i;
    /* 只有 ServiceTimebase1kHz 消费；低优先级 HostRx 更新配置时持短临界区。
     * 控制任务在本函数中不等待队列、外设或目录请求。 */
    if (s_stream.op == 0u) { return; }
    if ((s_stream.duration_ms != 0u) &&
        ((uint32_t)(now_us - s_stream_start_us) >= (uint32_t)s_stream.duration_ms * 1000u))
    {
        s_stream.op = 0u;
        return;
    }
    if ((int32_t)(now_us - s_stream_next_us) < 0) { return; }
    period = 1000000u / s_stream.hz;
    s_stream_next_us += period;
    if ((int32_t)(now_us - s_stream_next_us) >= 0) { s_stream_next_us = now_us + period; }
    valid = s_debug_capture(now_us, bits);
    for (i = 0u; i < s_stream.count; ++i)
    {
        uint8_t index = s_stream_indices[i];
        if ((valid & ((uint64_t)1u << index)) != 0u) { mask |= (uint16_t)(1u << i); }
        Bytes_PutU32(&payload[PROTO_DEBUG_SAMPLE_BASE_BYTES + 4u * i], bits[index]);
    }
    Bytes_PutU32(payload, now_us);
    Bytes_PutU16(&payload[4], mask);
    payload[6] = s_stream.count;
    payload[7] = 0u;
    (void)HostTx_TrySubmit(PROTO_RESPONSE_ID(PROTO_MSG_DEBUG_STREAM), PROTO_STATUS_OK, ++s_stream_sequence,
                           s_stream.token, 0u, payload,
                           (uint16_t)(PROTO_DEBUG_SAMPLE_BASE_BYTES + 4u * s_stream.count));
}
