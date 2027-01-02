/* 测试串口协议：0x52命令、0x53状态v2、0x54参数与0x55原始CAN诊断。 */
#include "host_motor_test.h"
#include "motor_test.h"
#include "host_tx.h"
#include "bytes.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "task.h"
#include "board/board_can.h"
#include <string.h>

/* Host RX复制事务，Control拍取走并执行；临界区不包含电机计算或发送。 */
static struct
{
    MotorTestCommand_t command;
    uint16_t seq;
    uint8_t pending;
} s_motor_test_request;

/* IEEE754位模式用显式小端整数搬运，避免未对齐访问。 */
static float ReadFloat(const uint8_t *p)
{
    uint32_t bits = Bytes_GetU32(p);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}
/* 显式编码float，不发送裸C结构体。 */
static void WriteFloat(uint8_t *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    Bytes_PutU32(p, bits);
}
/* Keep the four-float wire layout: Kp/Ki/Kd/reserved zero. */
static void EncodePid(uint8_t *p, const DjiMotorPidConfig_t *pid)
{
    WriteFloat(p, pid->kp); WriteFloat(p + 4, pid->ki);
    WriteFloat(p + 8, pid->kd); WriteFloat(p + 12, 0.0f);
}
/* 只回状态，seq匹配原始请求；签名防止把别的APP当测试APP。 */
static void Reply(const ProtoFrame_t *frame, uint8_t status)
{
    (void)HostTx_SubmitTransaction(PROTO_RESPONSE_ID(frame->msg_id), status, frame->seq,
        0u, MOTOR_TEST_SIGNATURE, 0, 0u);
}
/* 请求先完整校验长度和保留字段，再占用单条待执行事务。 */
static void QueueCommand(const ProtoFrame_t *frame)
{
    MotorTestCommand_t command = {0};
    uint16_t expected;
    const uint8_t *p = frame->payload;
    int all;
    if (frame->length < 4u) { Reply(frame, PROTO_STATUS_ERR_LENGTH); return; }
    command.operation = p[0]; command.model = p[1]; command.mode = p[3];
    expected = command.operation == MOTOR_TEST_TARGET ? 8u :
        (command.operation == MOTOR_TEST_SPEED_PID || command.operation == MOTOR_TEST_POSITION_PID) ? 20u : 4u;
    if (frame->length != expected) { Reply(frame, PROTO_STATUS_ERR_LENGTH); return; }
    all = command.operation == MOTOR_TEST_STOP_ALL || command.operation == MOTOR_TEST_RESUME_ALL;
    if (command.operation < MOTOR_TEST_ADD || command.operation > MOTOR_TEST_RESUME_ALL ||
        (command.operation != MOTOR_TEST_ADD && command.operation != MOTOR_TEST_MODE && command.mode) ||
        (all ? (command.model || p[2]) :
         (command.model > DJI_MOTOR_M2006_C610 || p[2] < 1u || p[2] > DJI_MOTOR_SLOT_COUNT)))
    { Reply(frame, PROTO_STATUS_ERR_PARAM); return; }
    if (!all) command.slot = (uint8_t)(p[2] - 1u); /* Payload uses the physical ESC label. */
    if (command.operation == MOTOR_TEST_TARGET) command.target = ReadFloat(p + 4);
    if (expected == 20u)
    {
        command.pid.kp = ReadFloat(p + 4); command.pid.ki = ReadFloat(p + 8);
        command.pid.kd = ReadFloat(p + 12);
        if (ReadFloat(p + 16) != 0.0f) { Reply(frame, PROTO_STATUS_ERR_PARAM); return; }
    }
    taskENTER_CRITICAL();
    if (s_motor_test_request.pending)
    {
        taskEXIT_CRITICAL();
        Reply(frame, PROTO_STATUS_ERR_STATE);
        return;
    }
    s_motor_test_request.command = command;
    s_motor_test_request.seq = frame->seq;
    s_motor_test_request.pending = 1u;
    taskEXIT_CRITICAL();
}
/* 保留源时间计算年龄；状态不随查询续期。 */
static uint32_t AgeUs(const MotorTestEntry_t *entry, uint32_t now_us)
{
    return entry->have_feedback ? (uint32_t)(now_us - entry->rx_timestamp_us) : UINT32_MAX;
}
/* 固定两页，每页4槽；88B载荷不超过UART发送容量。
 * bit2为业务启动标志，速度0闭环暂停仍报未启动；反馈在线另由源时间判断。 */
static void SendState(const ProtoFrame_t *frame, const MotorTestSnapshot_t *snapshot)
{
    uint8_t payload[88] = {2u}; /* v2的bit2表示业务启动，暂停零速制动为0。 */
    uint8_t page = frame->payload[0];
    unsigned i;
    uint32_t now_us = SystemTimebase_NowUs();
    if (page > 1u) { Reply(frame, PROTO_STATUS_ERR_PARAM); return; }
    payload[1] = page;
    for (i = 0u; i < MOTOR_TEST_SLOTS; ++i)
        if (snapshot->entries[i].configured) payload[2] |= (uint8_t)(1u << i);
    Bytes_PutU32(payload + 4, snapshot->timestamp_us);
    for (i = 0u; i < 4u; ++i)
    {
        unsigned slot = page * 4u + i;
        const MotorTestEntry_t *entry = &snapshot->entries[slot];
        uint8_t *p = payload + 8u + i * 20u;
        uint32_t age = AgeUs(entry, now_us);
        p[0] = (uint8_t)slot; p[1] = entry->model; p[2] = entry->mode;
        p[3] = (uint8_t)((entry->configured ? 1u : 0u) |
            (age < DJI_MOTOR_FEEDBACK_TIMEOUT_US ? 2u : 0u) | (entry->running ? 4u : 0u) |
            (entry->have_feedback ? 8u : 0u));
        WriteFloat(p + 4, entry->target); WriteFloat(p + 8, entry->speed_rad_s);
        WriteFloat(p + 12, entry->position_rad);
        Bytes_PutU16(p + 16, (uint16_t)(age / 1000u < 65535u ? age / 1000u : 65535u));
    }
    (void)HostTx_SubmitTransaction(PROTO_RESPONSE_ID(frame->msg_id), 0u, frame->seq,
        0u, MOTOR_TEST_SIGNATURE, payload, sizeof(payload));
}
/* 专用消息只在本APP注册；不复用退役0x50/0x51，也不更改原调试/OTA。 */
void HostMotorTest_Request(const ProtoFrame_t *frame)
{
    MotorTestSnapshot_t snapshot;
    if (frame->status || frame->op_id || frame->value) { Reply(frame, PROTO_STATUS_ERR_PARAM); return; }
    if (frame->msg_id == MOTOR_TEST_MSG_RAW_CAN)
    {
        CanFrame_t raw;
        uint8_t payload[20] = {1u};
        if (frame->length != 2u) { Reply(frame, PROTO_STATUS_ERR_LENGTH); return; }
        if (!Can_ReadLatest(CAN_BUS_2, Bytes_GetU16(frame->payload), &raw))
        { Reply(frame, PROTO_STATUS_ERR_STATE); return; }
        payload[1] = raw.dlc;
        Bytes_PutU16(payload + 2, raw.std_id);
        Bytes_PutU32(payload + 4, raw.rx_timestamp_us);
        Bytes_PutU32(payload + 8, raw.sequence);
        memcpy(payload + 12, raw.data, 8u);
        (void)HostTx_SubmitTransaction(PROTO_RESPONSE_ID(frame->msg_id), 0u, frame->seq,
            0u, MOTOR_TEST_SIGNATURE, payload, sizeof(payload));
        return;
    }
    if (frame->msg_id == MOTOR_TEST_MSG_COMMAND) { QueueCommand(frame); return; }
    if (frame->length != 1u) { Reply(frame, PROTO_STATUS_ERR_LENGTH); return; }
    if (!MotorTest_GetSnapshot(&snapshot)) { Reply(frame, PROTO_STATUS_ERR_STATE); return; }
    if (frame->msg_id == MOTOR_TEST_MSG_STATE) SendState(frame, &snapshot);
    else
    {
        uint8_t slot = frame->payload[0], payload[44] = {1u};
        const MotorTestEntry_t *entry;
        if (slot >= MOTOR_TEST_SLOTS) { Reply(frame, PROTO_STATUS_ERR_PARAM); return; }
        entry = &snapshot.entries[slot];
        if (!entry->configured) { Reply(frame, PROTO_STATUS_ERR_STATE); return; }
        payload[1] = slot; payload[2] = entry->model; payload[3] = entry->mode;
        EncodePid(payload + 4, &entry->speed_pid); EncodePid(payload + 20, &entry->position_pid);
        WriteFloat(payload + 36, entry->model == DJI_MOTOR_GM6020 ? 20.0f : 900.0f);
        Bytes_PutU16(payload + 40, (uint16_t)entry->command_raw);
        Bytes_PutU16(payload + 42, (uint16_t)entry->current_raw);
        (void)HostTx_SubmitTransaction(PROTO_RESPONSE_ID(frame->msg_id), 0u, frame->seq,
            0u, MOTOR_TEST_SIGNATURE, payload, sizeof(payload));
    }
}
/* Control任务是电机计算/命令组表的唯一运行期所有者；维护态仍允许STOP。 */
void HostMotorTest_ApplyPending(int output_enabled)
{
    MotorTestCommand_t command;
    uint16_t seq;
    uint8_t status;
    taskENTER_CRITICAL();
    if (!s_motor_test_request.pending) { taskEXIT_CRITICAL(); return; }
    command = s_motor_test_request.command;
    seq = s_motor_test_request.seq;
    s_motor_test_request.pending = 0u;
    taskEXIT_CRITICAL();
    status = !output_enabled && command.operation != MOTOR_TEST_STOP &&
        command.operation != MOTOR_TEST_STOP_ALL && command.operation != MOTOR_TEST_REMOVE ?
        PROTO_STATUS_ERR_STATE : MotorTest_Apply(&command);
    (void)HostTx_TrySubmit(PROTO_RESPONSE_ID(MOTOR_TEST_MSG_COMMAND), status, seq,
        0u, MOTOR_TEST_SIGNATURE, 0, 0u);
}
