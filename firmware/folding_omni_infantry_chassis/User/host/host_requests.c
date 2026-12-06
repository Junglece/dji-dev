/* 完整主机请求的同步分派，通过公开API调用APP/设备。 */
#include "host_requests.h"

#include <string.h>

#include "system_boot.h"
#include "system_state.h"
#include "board/board_can.h"
#include "service_timebase_1khz.h"
#include "host_parameters.h"
#include "host_debug.h"
#include "host_link.h"
#include "host_tx.h"
#include "protocol_ids.h"
#include "status_messages.h"
#include "system_messages.h"
#include "system_timebase_1mhz.h"

/* 回复不带payload的请求状态。 */
static void HostRequests_SendStatus(uint8_t req_msg_id, uint16_t seq, uint8_t status)
{
    (void)HostTx_SubmitTransaction(PROTO_RESPONSE_ID(req_msg_id), status, seq, 0u, 0u, 0, 0u);
}

/* 回复当前协议版本和OTA块大小。 */
static void HostRequests_HandlePing(const ProtoFrame_t *frame)
{
    uint8_t info[PROTO_SYSTEM_CAPABILITY_BYTES];
    uint16_t info_length;
    ProtoSystemCapability_t capability;

    capability.protocol_version = PROTO_VERSION;
    capability.ota_block_bytes = PROTO_OTA_BLOCK_BYTES;
    info_length = ProtoSystem_EncodeCapability(info, (uint16_t)sizeof(info), &capability);
    (void)HostTx_SubmitTransaction(PROTO_RESPONSE_ID(PROTO_MSG_PING), PROTO_STATUS_OK,
                                   frame->seq, 0u, 0u, info, info_length);
}

/* 进入维护、停止遥测并等待应答发送，然后请求升级复位。 */
static void HostRequests_HandleEnterUpgrade(const ProtoFrame_t *frame)
{
    SystemState_BeginMaintenance();
    HostDebug_Stop();
    /* 升级前提交并等待本项应答发送结果；之后按请求复位。发送失败不阻止进入Bootloader。 */
    (void)HostTx_SubmitAndFlush(PROTO_RESPONSE_ID(frame->msg_id), PROTO_STATUS_OK, frame->seq, 0u, 0u,
                                       0, 0u, PROTO_HOST_TIMEOUT_MS);

    /* 安全态、Boot Request和复位统一由APP升级入口执行。 */
    SystemBoot_RequestUpgrade(); /* 不返回 */
}

/* 汇总各模块诊断和APP阶段；不改变控制或设备状态。 */
static void HostRequests_HandleStatusQuery(const ProtoFrame_t *frame)
{
    ProtoStatusSnapshot_t status;
    uint8_t payload[PROTO_STATUS_SNAPSHOT_BYTES];
    uint16_t length;
    HostLinkDiag_t link;
    ServiceTimebase1kHzDiag_t tick;
    CanBusDiag_t can;
    SystemState_t lifecycle;

    HostLink_GetDiagnostics(&link);
    ServiceTimebase1kHz_GetDiagnostics(&tick);
    Can_GetBusDiag(CAN_BUS_2, &can);

    (void)memset(&status, 0, sizeof(status)); /* 未填的协议保留字段保持0。 */
    status.uptime_ms = SystemTimebase_NowMs();
    if (SystemState_Get(&lifecycle))
    {
        status.phase = (uint8_t)lifecycle.phase;
        status.control_output_allowed = lifecycle.output_enabled;
        status.lifecycle_valid = 1u;
    }

    status.tick_periods_run = tick.periods_run;
    status.tick_missed_periods = tick.missed_periods;
    status.tick_max_exec_us = tick.max_exec_us;
    status.tick_max_release_latency_us = tick.max_release_latency_us;

    status.rx_bytes = link.rx_bytes;
    status.rx_lost_bytes = link.rx_lost_bytes;
    status.frames_ok = link.frames_ok;
    status.crc_errors = link.crc_errors;
    status.length_errors = link.length_errors;
    status.frame_timeouts = link.frame_timeouts;
    status.unknown_msg_id = link.unknown_msg_id;
    status.tx_sent = link.tx_sent;
    status.tx_dropped = link.tx_dropped;

    status.can2_rx_frames = can.rx_frames;
    status.can2_tx_sent = can.tx_sent;
    status.can2_rx_overrun = can.rx_fifo_overrun;

    status.stack_free_count = (uint8_t)PROTO_TASK_SLOT_COUNT;
    status.stack_free_words[PROTO_TASK_SLOT_CAN_TX] = (uint16_t)can.stack_free_words_tx;
    status.stack_free_words[PROTO_TASK_SLOT_UART_RX] = (uint16_t)link.task_stack_free_words;
    status.stack_free_words[PROTO_TASK_SLOT_UART_TX] = (uint16_t)link.tx_task_stack_free_words;

    length = ProtoStatus_EncodeSnapshot(payload, (uint16_t)sizeof(payload), &status);
    (void)HostTx_SubmitTransaction(PROTO_RESPONSE_ID(PROTO_MSG_STATUS_QUERY), PROTO_STATUS_OK,
                                   frame->seq, 0u, 0u, payload, length);
}

/* 读取默认或活动配置，共用组装、编码和发送；失败也返回当前快照。 */
static void HostRequests_SendConfigSnapshot(uint8_t req_msg_id, uint16_t seq, uint8_t status,
                                            uint32_t value, uint8_t which)
{
    HostParametersData_t config;
    ProtoConfigSnapshot_t snapshot;
    uint8_t payload[PROTO_CONFIG_SNAPSHOT_BYTES];
    uint16_t length;

    (void)memset(&config, 0, sizeof(config));
    if (which == PROTO_CONFIG_WHICH_DEFAULTS)
        HostParameters_ReadDefaults(&config);
    else if (!HostParameters_Get(&config))
        status = PROTO_STATUS_ERR_STATE; /* 未就绪不能冒充有效零值。 */

    snapshot.revision = config.revision;
    snapshot.dirty = config.dirty;
    snapshot.which = which;
    snapshot.count = (uint8_t)PROTO_PARAM_COUNT;
    (void)memcpy(snapshot.values, config.values, sizeof(snapshot.values));
    length = ProtoConfig_EncodeSnapshot(payload, (uint16_t)sizeof(payload), &snapshot);
    (void)HostTx_SubmitTransaction(PROTO_RESPONSE_ID(req_msg_id), status, seq, 0u,
                                   value, payload, length);
}

/* 按请求选择源码默认值或RAM；非法请求附带活动快照。 */
static void HostRequests_HandleConfigRead(const ProtoFrame_t *frame)
{
    uint8_t status = PROTO_STATUS_OK;
    uint8_t which = PROTO_CONFIG_WHICH_ACTIVE;

    if (frame->length != PROTO_CONFIG_READ_BYTES)
        status = PROTO_STATUS_ERR_LENGTH;
    else if (frame->payload[0] != PROTO_CONFIG_WHICH_ACTIVE &&
             frame->payload[0] != PROTO_CONFIG_WHICH_DEFAULTS)
        status = PROTO_STATUS_ERR_PARAM;
    else
        which = frame->payload[0];

    HostRequests_SendConfigSnapshot(frame->msg_id, frame->seq, status, 0u, which);
}

/* 校验完整候选并调用配置所有者，回复实际活动值及非法槽位。 */
static void HostRequests_HandleConfigWrite(const ProtoFrame_t *frame)
{
    ProtoConfigWrite_t request;
    uint8_t rejected = 0u;
    uint8_t status = PROTO_STATUS_OK;

    if (!ProtoConfig_DecodeWriteRequest(frame->payload, frame->length, &request))
        status = PROTO_STATUS_ERR_LENGTH;
    else if (!HostParameters_Apply(request.values, request.count, &rejected))
        status = PROTO_STATUS_ERR_PARAM;

    HostRequests_SendConfigSnapshot(frame->msg_id, frame->seq, status, rejected,
                                    PROTO_CONFIG_WHICH_ACTIVE);
}

/* 把通信RAM配置恢复为源码默认值并应答；长度不符则保持原值。 */
static void HostRequests_HandleConfigReset(const ProtoFrame_t *frame)
{
    uint8_t status = PROTO_STATUS_OK;
    if (frame->length != 0u)
        status = PROTO_STATUS_ERR_LENGTH;
    else
        HostParameters_Reset();

    HostRequests_SendConfigSnapshot(frame->msg_id, frame->seq, status, 0u,
                                    PROTO_CONFIG_WHICH_ACTIVE);
}

/* 在接收任务内同步处理一帧完整请求；返回分类供链路计数，不持有帧指针。 */
HostRequestResult_e HostRequests_Handle(const ProtoFrame_t *frame)
{
    if (PROTO_IS_RESPONSE(frame->msg_id) != 0u)
    {
        return HOST_REQUEST_RESPONSE_IGNORED; /* 不回应响应 */
    }

    switch (frame->msg_id)
    {
    case PROTO_MSG_PING:
        HostRequests_HandlePing(frame);
        break;

    case PROTO_MSG_ENTER_UPGRADE:
        HostRequests_HandleEnterUpgrade(frame);
        break;

    case PROTO_MSG_STATUS_QUERY:
        HostRequests_HandleStatusQuery(frame);
        break;

    case PROTO_MSG_CONFIG_READ:
        HostRequests_HandleConfigRead(frame);
        break;

    case PROTO_MSG_CONFIG_WRITE:
        HostRequests_HandleConfigWrite(frame);
        break;

    case PROTO_MSG_CONFIG_RESET:
        HostRequests_HandleConfigReset(frame);
        break;

    case PROTO_MSG_DEBUG_CATALOG:
    case PROTO_MSG_DEBUG_READ:
    case PROTO_MSG_DEBUG_WRITE:
    case PROTO_MSG_DEBUG_STREAM:
    {
        uint8_t payload[PROTO_DEBUG_DESCRIPTOR_BYTES];
        uint16_t length;
        uint32_t value;
        uint8_t status = HostDebug_Request(frame, payload, &length, &value);
        (void)HostTx_SubmitTransaction(PROTO_RESPONSE_ID(frame->msg_id), status, frame->seq, 0u,
                                       value, payload, length);
        break;
    }

    case PROTO_MSG_SESSION_START:
    case PROTO_MSG_ABORT:
    case PROTO_MSG_IMAGE_BEGIN:
    case PROTO_MSG_IMAGE_DATA:
    case PROTO_MSG_IMAGE_END:
        /* OTA 消息属于 Bootloader：APP 收到说明上位机尚未请求进入升级 */
        HostRequests_SendStatus(frame->msg_id, frame->seq, PROTO_STATUS_ERR_STATE);
        return HOST_REQUEST_OTA_REJECTED;

    default:
        HostRequests_SendStatus(frame->msg_id, frame->seq, PROTO_STATUS_ERR_MSG_ID);
        return HOST_REQUEST_UNKNOWN;
    }
    return HOST_REQUEST_HANDLED;
}
