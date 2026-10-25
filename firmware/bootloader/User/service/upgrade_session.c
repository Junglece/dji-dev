/* 系统/OTA消息分派、升级阶段和存储结果映射。 */
#include "upgrade_session.h"

#include "app_image_layout.h"
#include "frame.h"
#include "image_store.h"
#include "ota_messages.h"
#include "protocol_ids.h"
#include "system_messages.h"
#include "upgrade_uart_port.h"

#include "stm32f4xx_hal.h"

/* 升级会话：解码完整帧、推进阶段并映射存储结果。
 * WAITING→ERASING→RECEIVING→VERIFYING→DONE；长操作失败进入FAILED。
 * ERASING/VERIFYING在下一轮Poll执行，使主循环先切换灯效；不是异步Flash操作。 */

#define UPGRADE_TX_BYTES \
    (PROTO_HEADER_BYTES + PROTO_OTA_SESSION_FAILED_BYTES + PROTO_CRC_BYTES)

typedef struct
{
    UpgradePhase_e phase;
    uint16_t       deferred_seq;
    uint32_t       op_seq;
    uint32_t       op_id;
    ProtoOtaImageBegin_t image;
    uint32_t       last_rx_activity_ms;
} UpgradeSessionContext_t;

static UpgradeSessionContext_t s_session;
static FrameParser_t            s_parser;
static ProtoFrame_t             s_frame;
static uint8_t                  s_tx[UPGRADE_TX_BYTES];

/* 读取存储层的下一期望字节偏移。 */
static uint32_t Session_NextOffset(void)
{
    return ImageStore_NextOffset();
}

/* 判断当前阶段是否允许操作已建立的传输。 */
static int Session_IsOpen(void)
{
    return ((s_session.phase == UPGRADE_PHASE_RECEIVING) ||
            (s_session.phase == UPGRADE_PHASE_VERIFYING)) ? 1 : 0;
}

/* 清空本轮镜像数据，不隐式修改阶段；状态迁移都留在调用点，便于审阅。 */
static void Session_ClearTransfer(void)
{
    s_session.op_id                  = 0u;
    s_session.image.target_profile   = 0u;
    s_session.image.image_size       = 0u;
    s_session.image.image_crc32      = 0u;
    s_session.image.firmware_version = 0u;
    s_session.image.block_bytes      = 0u;
    s_session.image.reserved         = 0u;
    s_session.last_rx_activity_ms    = HAL_GetTick();
    ImageStore_Reset();
}

/* ------------------------- 发送与错误出口 ------------------------- */

/* 编码并同步发送一帧，不改变升级阶段或存储进度。 */
static void Session_Send(uint8_t msg_id, uint8_t status, uint16_t seq,
                         uint32_t op_id, uint32_t value,
                         const uint8_t *payload, uint16_t length)
{
    uint16_t total = Frame_Build(s_tx, msg_id, status, seq, op_id, value, payload, length);

    if (total != 0u)
    {
        (void)UpgradeUart_Send(s_tx, total);
    }
}

/* 按原请求序号回复当前操作号、状态码和相关值。 */
static void Session_Respond(uint8_t req_msg_id, uint16_t seq,
                            uint8_t status, uint32_t value)
{
    Session_Send(PROTO_RESPONSE_ID(req_msg_id), status, seq,
                 s_session.op_id, value, 0, 0u);
}

/* 会话异常终止只有这一个出口：回应当前请求、主动报告失败、清理本轮数据。 */
static void Session_Fail(uint8_t req_msg_id, uint16_t seq,
                         uint8_t status, uint32_t value)
{
    uint8_t detail[PROTO_OTA_SESSION_FAILED_BYTES];
    uint16_t detail_length;
    uint32_t failed_op_id = s_session.op_id;
    ProtoOtaSessionFailed_t failure;

    if (req_msg_id != 0u)
    {
        Session_Respond(req_msg_id, seq, status, value);
    }
    failure.reason       = (uint32_t)status;
    failure.detail_value = value;
    detail_length = ProtoOta_EncodeSessionFailed(detail, (uint16_t)sizeof(detail),
                                                  &failure);
    Session_Send(PROTO_MSG_SESSION_FAILED, status, 0u, failed_op_id, 0u,
                 detail, detail_length);

    s_session.phase        = UPGRADE_PHASE_FAILED;
    s_session.deferred_seq = 0u;
    Session_ClearTransfer();
    FrameParser_Init(&s_parser);
}

/* 把镜像块写入结果映射为线上状态码。 */
static uint8_t Session_MapStoreWriteStatus(ImageStoreResult_e result)
{
    switch (result)
    {
        case IMAGE_STORE_OK:           return PROTO_STATUS_OK;
        case IMAGE_STORE_ERR_OFFSET:   return PROTO_STATUS_ERR_OFFSET;
        case IMAGE_STORE_ERR_CONFLICT: return PROTO_STATUS_ERR_CONFLICT;
        case IMAGE_STORE_ERR_SIZE:     return PROTO_STATUS_ERR_LENGTH;
        case IMAGE_STORE_ERR_PROGRAM:  return PROTO_STATUS_ERR_PROGRAM;
        default:                       return PROTO_STATUS_ERR_INTERNAL;
    }
}

/* ------------------------- 阶段驱动的长操作 ------------------------- */

/* 执行预约擦除，完成后才回复IMAGE_BEGIN并转入接收阶段。 */
static void Session_DoErase(void)
{
    ImageStoreResult_e result;
    uint16_t seq = s_session.deferred_seq;

    s_session.deferred_seq = 0u;
    result = ImageStore_Begin(s_session.image.image_size);
    if (result != IMAGE_STORE_OK)
    {
        Session_Fail(PROTO_MSG_IMAGE_BEGIN, seq,
                     (result == IMAGE_STORE_ERR_SIZE) ? PROTO_STATUS_ERR_SIZE
                                                      : PROTO_STATUS_ERR_ERASE,
                     0u);
        return;
    }

    s_session.phase               = UPGRADE_PHASE_RECEIVING;
    s_session.last_rx_activity_ms = HAL_GetTick();
    Session_Respond(PROTO_MSG_IMAGE_BEGIN, seq, PROTO_STATUS_OK, 0u);
}

/* 执行已预约镜像复核；应答成功后置DONE，失败统一结束本轮。 */
static void Session_DoVerify(void)
{
    ImageStoreResult_e result;
    uint32_t actual = 0u;
    uint16_t seq = s_session.deferred_seq;

    s_session.deferred_seq = 0u;
    result = ImageStore_Finalize(s_session.image.image_crc32, &actual);
    switch (result)
    {
        case IMAGE_STORE_OK:
            Session_Respond(PROTO_MSG_IMAGE_END, seq, PROTO_STATUS_OK, 0u);
            s_session.phase = UPGRADE_PHASE_DONE;
            break;
        case IMAGE_STORE_ERR_CRC32:
            Session_Fail(PROTO_MSG_IMAGE_END, seq, PROTO_STATUS_ERR_CRC32, actual);
            break;
        case IMAGE_STORE_ERR_VECTOR:
            Session_Fail(PROTO_MSG_IMAGE_END, seq, PROTO_STATUS_ERR_VECTOR, 0u);
            break;
        case IMAGE_STORE_ERR_SIZE:
        case IMAGE_STORE_ERR_OFFSET:
            Session_Fail(PROTO_MSG_IMAGE_END, seq, PROTO_STATUS_ERR_SIZE,
                         Session_NextOffset());
            break;
        case IMAGE_STORE_ERR_PROGRAM:
        default:
            Session_Fail(PROTO_MSG_IMAGE_END, seq, PROTO_STATUS_ERR_PROGRAM, 0u);
            break;
    }
}

/* ------------------------- 消息处理 ------------------------- */

/* 回复系统/会话能力；不创建镜像操作或擦写Flash。 */
static void Session_HandleCapability(uint8_t req_msg_id, uint16_t seq)
{
    uint8_t info[PROTO_SYSTEM_CAPABILITY_BYTES];
    uint16_t info_length;
    ProtoSystemCapability_t capability;

    capability.protocol_version = PROTO_VERSION;
    capability.ota_block_bytes  = PROTO_OTA_BLOCK_BYTES;
    info_length = ProtoSystem_EncodeCapability(info, (uint16_t)sizeof(info),
                                                &capability);
    Session_Send(PROTO_RESPONSE_ID(req_msg_id), PROTO_STATUS_OK, seq,
                 0u, 0u, info, info_length);
}

/* 重置本轮传输并返回协议能力，允许主机重新开始。 */
static void Session_HandleSessionStart(const ProtoFrame_t *frame)
{
    /* SESSION_START 的语义就是“开始/重开”：无论上一轮停在哪，都回到等待态。 */
    Session_ClearTransfer();
    s_session.deferred_seq = 0u;
    s_session.phase        = UPGRADE_PHASE_WAITING;
    Session_HandleCapability(PROTO_MSG_SESSION_START, frame->seq);
}

/* 回复放弃请求并回到等待阶段，不恢复已擦除的旧APP。 */
static void Session_HandleAbort(const ProtoFrame_t *frame)
{
    Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_OK, 0u);
    Session_ClearTransfer();
    s_session.deferred_seq = 0u;
    s_session.phase        = UPGRADE_PHASE_WAITING;
}

/* 检查长度、块大小、4字节对齐和保留字段。 */
static uint8_t Session_ValidateImageDescriptor(const ProtoOtaImageBegin_t *image)
{
    if ((image->image_size < APP_IMAGE_MIN_BYTES) ||
        (image->image_size > APP_IMAGE_MAX_BYTES) ||
        ((image->image_size & 3u) != 0u))
    {
        return PROTO_STATUS_ERR_SIZE;
    }
    if ((image->block_bytes == 0u) ||
        (image->block_bytes > PROTO_OTA_BLOCK_BYTES) ||
        ((image->block_bytes & 3u) != 0u) ||
        (image->reserved != 0u))
    {
        return PROTO_STATUS_ERR_PARAM;
    }

    /* target_profile 与 firmware_version 已完成解码和会话保存；
     * P1 尚未建立 Profile 注册表与防回滚规则，因此本阶段不伪造校验策略。 */
    return PROTO_STATUS_OK;
}

/* 解码并校验镜像声明，分配操作号并预约擦除。 */
static void Session_HandleImageBegin(const ProtoFrame_t *frame)
{
    ProtoOtaImageBegin_t image;
    uint8_t status;

    if (ProtoOta_DecodeImageBegin(frame->payload, frame->length, &image) == 0)
    {
        Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_ERR_LENGTH, 0u);
        return;
    }

    status = Session_ValidateImageDescriptor(&image);
    if (status != PROTO_STATUS_OK)
    {
        Session_Respond(frame->msg_id, frame->seq, status, 0u);
        return;
    }

    s_session.op_seq++;
    s_session.op_id = s_session.op_seq;
    s_session.image = image;
    ImageStore_Reset();

    s_session.deferred_seq = frame->seq;
    s_session.phase        = UPGRADE_PHASE_ERASING;
}

/* 校验阶段、操作号和偏移后写块，回复下一期望偏移。 */
static void Session_HandleImageData(const ProtoFrame_t *frame)
{
    uint32_t offset = frame->value;
    uint32_t length = (uint32_t)frame->length;
    uint32_t expected = Session_NextOffset();
    ImageStoreResult_e result;
    uint8_t status;

    if (Session_IsOpen() == 0)
    {
        Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_ERR_STATE, expected);
        return;
    }
    if (frame->op_id != s_session.op_id)
    {
        Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_ERR_OP_ID, expected);
        return;
    }
    if ((length == 0u) || ((length & 3u) != 0u) ||
        (length > s_session.image.block_bytes) || ((offset & 3u) != 0u))
    {
        Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_ERR_LENGTH, expected);
        return;
    }
    if ((offset > expected) || ((offset + length) < offset) ||
        ((offset + length) > s_session.image.image_size))
    {
        Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_ERR_OFFSET, expected);
        return;
    }

    result = ImageStore_Write(offset, frame->payload, length);
    status = Session_MapStoreWriteStatus(result);
    if ((result == IMAGE_STORE_OK) && (offset == expected))
    {
        s_session.last_rx_activity_ms = HAL_GetTick();
    }
    Session_Respond(frame->msg_id, frame->seq, status, Session_NextOffset());
}

/* 核对首尾声明及接收长度，成功后预约整镜像复核。 */
static void Session_HandleImageEnd(const ProtoFrame_t *frame)
{
    uint32_t expected = Session_NextOffset();
    ProtoOtaImageEnd_t image_end;

    if (Session_IsOpen() == 0)
    {
        Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_ERR_STATE, expected);
        return;
    }
    if (frame->op_id != s_session.op_id)
    {
        Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_ERR_OP_ID, expected);
        return;
    }
    if (ProtoOta_DecodeImageEnd(frame->payload, frame->length, &image_end) == 0)
    {
        Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_ERR_LENGTH, expected);
        return;
    }
    if ((image_end.image_size != s_session.image.image_size) ||
        (image_end.image_crc32 != s_session.image.image_crc32))
    {
        /* 收尾声明与 IMAGE_BEGIN 不一致：语义是"两次声明冲突"，不是字段本身非法 */
        Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_ERR_CONFLICT, expected);
        return;
    }
    if (expected != s_session.image.image_size)
    {
        Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_ERR_SIZE, expected);
        return;
    }

    s_session.deferred_seq = frame->seq;
    s_session.phase        = UPGRADE_PHASE_VERIFYING;
}

/* 按消息号同步分派请求，忽略响应帧，不保存借用的payload指针。 */
static void Session_Dispatch(const ProtoFrame_t *frame)
{
    if (PROTO_IS_RESPONSE(frame->msg_id) != 0u)
    {
        return;
    }

    switch (frame->msg_id)
    {
        case PROTO_MSG_SESSION_START: Session_HandleSessionStart(frame);             break;
        case PROTO_MSG_PING:          Session_HandleCapability(PROTO_MSG_PING,
                                                                 frame->seq);       break;
        case PROTO_MSG_ABORT:         Session_HandleAbort(frame);                    break;
        case PROTO_MSG_IMAGE_BEGIN:   Session_HandleImageBegin(frame);               break;
        case PROTO_MSG_IMAGE_DATA:    Session_HandleImageData(frame);                break;
        case PROTO_MSG_IMAGE_END:     Session_HandleImageEnd(frame);                 break;
        default:
            Session_Respond(frame->msg_id, frame->seq, PROTO_STATUS_ERR_MSG_ID, 0u);
            break;
    }
}

/* ------------------------- 对外接口 ------------------------- */

/* 初始化解析器、USART1端口和会话RAM上下文。 */
void UpgradeSession_Init(void)
{
    FrameParser_Init(&s_parser);
    UpgradeUart_Init();

    s_session.phase        = UPGRADE_PHASE_WAITING;
    s_session.deferred_seq = 0u;
    s_session.op_seq       = 0u;
    Session_ClearTransfer();
}

/* 推进一次长操作或最多一个完整帧，并处理串口故障和残帧超时。 */
UpgradePhase_e UpgradeSession_Poll(void)
{
    uint8_t byte;

    if (s_session.phase == UPGRADE_PHASE_ERASING)
    {
        Session_DoErase();
        return s_session.phase;
    }
    if (s_session.phase == UPGRADE_PHASE_VERIFYING)
    {
        Session_DoVerify();
        return s_session.phase;
    }

    /* ISR 只记故障；协议解析器始终在主循环里重置，不存在并发修改。 */
    if (UpgradeUart_TakeFaults() != UPGRADE_UART_FAULT_NONE)
    {
        UpgradeUart_DiscardRx();
        FrameParser_Init(&s_parser);
        s_session.last_rx_activity_ms = HAL_GetTick();
        return s_session.phase;
    }

    while (UpgradeUart_ReadByte(&byte) != 0)
    {
        int parsed;

        s_session.last_rx_activity_ms = HAL_GetTick();
        parsed = FrameParser_Push(&s_parser, byte, &s_frame);
        if (parsed > 0)
        {
            Session_Dispatch(&s_frame);
            return s_session.phase;       /* 每轮最多处理一帧，先让调用方刷新灯效 */
        }
        if (parsed < 0)
        {
            if (PROTO_IS_RESPONSE(s_frame.msg_id) == 0u)
            {
                Session_Send(PROTO_RESPONSE_ID(s_frame.msg_id), PROTO_STATUS_ERR_CRC16,
                             s_frame.seq, s_session.op_id, Session_NextOffset(), 0, 0u);
            }
            return s_session.phase;
        }
    }

    /* 只有残帧才计时；完整帧之间允许主机等待响应或人工停顿。 */
    if ((s_parser.count != 0u) &&
        ((HAL_GetTick() - s_session.last_rx_activity_ms) > PROTO_BL_FRAME_TIMEOUT_MS))
    {
        if (Session_IsOpen() != 0)
        {
            Session_Fail(0u, 0u, PROTO_STATUS_ERR_TIMEOUT,
                         (uint32_t)s_parser.count);
        }
        else
        {
            FrameParser_Init(&s_parser);
        }
    }

    return s_session.phase;
}
