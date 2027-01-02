/* 整机板间通信：底盘运动命令、对小电脑姿态发送和目标接收。 */
#include "robot_link.h"
#include "robot_kinematics.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "board/board_can.h"
#include "chassis_command.h"
#include "operator_command.h"
#include "system_timebase_1mhz.h"
#include "task.h"
#include <math.h>
#include <string.h>

#define ROBOT_LINK_TWO_PI 6.28318530718f
#define ROBOT_LINK_PI     3.14159265359f
#define ROBOT_LINK_RAD_PER_CDEG 0.000174532925199f

RobotLinkDiag_t g_robot_link_diag;
static StaticQueue_t s_auto_aim_queue_control;
RobotLinkAutoAimTarget_t g_auto_aim_latest;
static QueueHandle_t s_auto_aim_queue;
static StaticQueue_t s_link_referee_queue_control;
RobotLinkRefereeData_t g_link_referee_latest;
static QueueHandle_t s_link_referee_queue;
static uint32_t s_link_rx_sequence, s_link_last_tx_us;
static uint8_t s_link_have_rx, s_link_have_tx;
static uint32_t s_link_last_ui_us;
static uint8_t s_link_have_ui_tx;

/* 把一个有符号16位整数显式写为小端字节。 */
static void PutI16(uint8_t *dst, int16_t value)
{
    dst[0] = (uint8_t)((uint16_t)value & 0xFFu);
    dst[1] = (uint8_t)(((uint16_t)value >> 8) & 0xFFu);
}

/* 按小端读取16位无符号数，不依赖对齐或主机字节序。 */
static uint16_t GetU16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

/* 显式恢复补码符号，避免超范围无符号转有符号的实现相关行为。 */
static int32_t GetI16(const uint8_t *data)
{
    uint16_t value = GetU16(data);
    return value < 0x8000u ? (int32_t)value : (int32_t)value - 65536;
}

/* 四舍五入到0.01度，正负对称。 */
static int32_t ToCdeg(float angle)
{
    float value = angle / ROBOT_LINK_RAD_PER_CDEG;
    return (int32_t)(value >= 0.0f ? value + 0.5f : value - 0.5f);
}

/* 独立填写两轴有效位；无效量置0，保留字节全部为0。 */
static void EncodePose(const RobotState_t *state, uint8_t data[8])
{
    uint8_t i;
    for (i = 0u; i < 8u; ++i) data[i] = 0u;
    if ((state->valid_flags & ROBOT_STATE_HEADING_VALID) && isfinite(state->yaw_heading_rad))
    {
        float angle = fmodf(state->yaw_heading_rad, ROBOT_LINK_TWO_PI);
        int32_t value;
        if (angle >= ROBOT_LINK_PI) angle -= ROBOT_LINK_TWO_PI;
        if (angle < -ROBOT_LINK_PI) angle += ROBOT_LINK_TWO_PI;
        value = ToCdeg(angle);
        if (value >= 18000) value = -18000;
        PutI16(data, value);
        data[4] |= 1u;
    }
    if ((state->valid_flags & ROBOT_STATE_PITCH_VALID) && isfinite(state->pitch_rad) &&
        state->pitch_rad >= -ROBOT_LINK_PI * 0.5f && state->pitch_rad <= ROBOT_LINK_PI * 0.5f)
    {
        PutI16(data + 2, ToCdeg(state->pitch_rad));
        data[4] |= 2u;
    }
}

/* 无目标帧仍是合法消息，仅角度和距离清零。整帧校验失败时不改写 out。 */
static int DecodeAutoAimTarget(const uint8_t *data, uint8_t dlc,
    uint32_t rx_timestamp_us, RobotLinkAutoAimTarget_t *out)
{
    RobotLinkAutoAimTarget_t result = {0};
    int32_t yaw, pitch;
    uint16_t distance;
    if (!data || !out || dlc != 8u || (data[6] & 0xFCu) || data[7]) return 0;
    result.rx_timestamp_us = rx_timestamp_us;
    result.fire_allowed = (uint8_t)((data[6] & 2u) != 0u);
    if (data[6] & 1u)
    {
        yaw = GetI16(data);
        pitch = GetI16(data + 2);
        distance = GetU16(data + 4);
        if (yaw < -18000 || yaw >= 18000 || pitch < -9000 || pitch > 9000)
            return 0;
        result.yaw_rad = (float)yaw * ROBOT_LINK_RAD_PER_CDEG;
        result.pitch_rad = (float)pitch * ROBOT_LINK_RAD_PER_CDEG;
        result.distance_m = (float)distance * 0.001f;
        result.valid = 1u;
    }
    *out = result;
    return 1;
}

/* 创建自瞄和裁判两个独立结果队列；不创建任务。 */
int RobotLink_Init(void)
{
    if (s_auto_aim_queue) return 0;
    s_auto_aim_queue = xQueueCreateStatic(1u, sizeof(g_auto_aim_latest),
                                          (uint8_t *)&g_auto_aim_latest, &s_auto_aim_queue_control);
    if (!s_auto_aim_queue) return 0;
    s_link_referee_queue = xQueueCreateStatic(1u, sizeof(g_link_referee_latest),
                                              (uint8_t *)&g_link_referee_latest, &s_link_referee_queue_control);
    return s_link_referee_queue != 0;
}

/* 每个接收序号只解析一次。坏帧整帧丢弃，队列仍保留上一帧的全部字段和接收时间。 */
static void ReceiveAutoAim(void)
{
    CanFrame_t frame;
    RobotLinkAutoAimTarget_t target;
    if (!s_auto_aim_queue || !Can_ReadLatest(ROBOT_LINK_PC_CAN_BUS, ROBOT_LINK_PC_TARGET_STD_ID, &frame) ||
        frame.bus != ROBOT_LINK_PC_CAN_BUS || frame.std_id != ROBOT_LINK_PC_TARGET_STD_ID ||
        (s_link_have_rx && frame.sequence == s_link_rx_sequence)) return;
    s_link_have_rx = 1u;
    s_link_rx_sequence = frame.sequence;
    if (DecodeAutoAimTarget(frame.data, frame.dlc, frame.rx_timestamp_us, &target))
        (void)xQueueOverwrite(s_auto_aim_queue, &target);
}

/* 角度回显只校验并返回诊断样本，不改写目标队列。 */
static void ReceiveAngleSample(void)
{
    static uint32_t last_sequence;
    static uint8_t have_sequence;
    CanFrame_t frame;
    uint8_t reply[8];
    int32_t yaw, pitch;
    if (!Can_ReadLatest(ROBOT_LINK_PC_CAN_BUS, ROBOT_LINK_ANGLE_SAMPLE_STD_ID, &frame) ||
        frame.bus != ROBOT_LINK_PC_CAN_BUS || frame.std_id != ROBOT_LINK_ANGLE_SAMPLE_STD_ID ||
        (have_sequence && frame.sequence == last_sequence)) return;
    have_sequence = 1u;
    last_sequence = frame.sequence;
    if (frame.dlc != sizeof(reply) || GetU16(frame.data) != ROBOT_LINK_ANGLE_ECHO_TAG) return;
    yaw = GetI16(frame.data + 4);
    pitch = GetI16(frame.data + 6);
    if (yaw < -18000 || yaw >= 18000 || pitch < -9000 || pitch > 9000) return;

    memcpy(reply, frame.data, 4u); /* 保留协议标识和请求序号。 */
    PutI16(reply + 4, (int16_t)yaw);
    PutI16(reply + 6, (int16_t)pitch);
    (void)Can_SubmitTx(ROBOT_LINK_PC_CAN_BUS, ROBOT_LINK_ANGLE_ECHO_STD_ID, reply, sizeof(reply));
}

/* 显式读取小端IEEE754弹速，不依赖CAN数组对齐。 */
static float GetFloat(const uint8_t *p)
{
    uint32_t bits = (uint32_t)GetU16(p) | ((uint32_t)GetU16(p + 2) << 16);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/* 一条CAN只更新它所属的裁判消息；坏长度不覆盖任何旧字段或时间。 */
static int DecodeReferee(const CanFrame_t *frame, unsigned message, RobotLinkRefereeData_t *r)
{
    const uint8_t *p = frame->data;
    uint32_t received_us = frame->rx_timestamp_us;
    switch (message)
    {
    case ROBOT_REFEREE_STATUS:
        if (frame->dlc != 8u || (p[6] & 0xF8u)) return 0;
        r->status.cooling_per_s = GetU16(p);
        r->status.heat_limit = GetU16(p + 2);
        r->status.bullet_speed_limit_m_s = (float)GetU16(p + 4) * 0.01f;
        r->status.power_output_flags = p[6];
        r->status.robot_id = p[7];
        r->status.rx_timestamp_us = received_us;
        break;
    case ROBOT_REFEREE_HEAT:
        if (frame->dlc != 6u) return 0;
        r->heat.buffer_energy_j = GetU16(p);
        r->heat.heat_17mm = GetU16(p + 2);
        r->heat.heat_42mm = GetU16(p + 4);
        r->heat.rx_timestamp_us = received_us;
        break;
    case ROBOT_REFEREE_BUFF:
        if (frame->dlc != 8u) return 0;
        r->buff.recovery_percent = p[0];
        r->buff.cooling_extra_per_s = GetU16(p + 1);
        r->buff.defense_percent = p[3];
        r->buff.vulnerability_percent = p[4];
        r->buff.attack_percent = GetU16(p + 5);
        r->buff.energy_flags = p[7];
        r->buff.rx_timestamp_us = received_us;
        break;
    case ROBOT_REFEREE_AMMO:
        if (frame->dlc != 8u) return 0;
        r->ammo.allowance_17mm = GetU16(p);
        r->ammo.allowance_42mm = GetU16(p + 2);
        r->ammo.gold = GetU16(p + 4);
        r->ammo.fortress_allowance_17mm = GetU16(p + 6);
        r->ammo.rx_timestamp_us = received_us;
        break;
    case ROBOT_REFEREE_SHOOT:
        if (frame->dlc != 7u) return 0;
        r->shoot.bullet_type = p[0];
        r->shoot.shooter_id = p[1];
        r->shoot.frequency_hz = p[2];
        r->shoot.initial_speed_m_s = GetFloat(p + 3);
        r->shoot.rx_timestamp_us = received_us;
        break;
    case ROBOT_REFEREE_GAME:
        if (frame->dlc != 3u) return 0;
        r->game.type = p[0] & 15u;
        r->game.progress = p[0] >> 4;
        r->game.stage_remaining_s = GetU16(p + 1);
        r->game.rx_timestamp_us = received_us;
        break;
    default:
        return 0;
    }
    r->received_mask |= 1u << message;
    return 1;
}

/* 控制拍末尾发布结果。云台和发射机构下一拍各读一份副本，读取互不消耗。 */
void RobotLink_Receive(void)
{
    RobotLinkRefereeData_t result = {0};
    unsigned i;
    int updated = 0;
    ReceiveAutoAim();
    if (s_auto_aim_queue) ReceiveAngleSample();
    if (!s_link_referee_queue) return;
    (void)xQueuePeek(s_link_referee_queue, &result, 0u);
    for (i = 0u; i < ROBOT_REFEREE_COUNT; ++i)
    {
        CanFrame_t frame;
        if (Can_ReadLatest(ROBOT_LINK_REFEREE_BUS, ROBOT_LINK_REFEREE_BASE_ID + i, &frame) &&
            frame.bus == ROBOT_LINK_REFEREE_BUS && frame.std_id == ROBOT_LINK_REFEREE_BASE_ID + i)
            updated |= DecodeReferee(&frame, i, &result);
    }
    if (updated) (void)xQueueOverwrite(s_link_referee_queue, &result);
}

/* 裁判各类信息随独立CAN帧更新；读取不续期、不返回可写内部地址。 */
int RobotLink_GetRefereeData(RobotLinkRefereeData_t *out)
{
    return s_link_referee_queue && out && xQueuePeek(s_link_referee_queue, out, 0u) == pdPASS;
}

/* 来源过期只清对应线上有效位，不停机、不恢复业务或篡改原始状态。 */
static void SendPose(void)
{
    RobotState_t state = {0};
    uint8_t data[8];
    uint32_t now_us;
    (void)RobotKinematics_GetOutput(&state);
    now_us = SystemTimebase_NowUs();
    if ((uint32_t)(now_us - state.imu_timestamp_us) >= ROBOT_LINK_PC_YAW_MAX_AGE_US)
        state.valid_flags &= (uint8_t)~ROBOT_STATE_HEADING_VALID;
    if ((uint32_t)(now_us - state.pitch_timestamp_us) >= ROBOT_LINK_PC_PITCH_MAX_AGE_US)
        state.valid_flags &= (uint8_t)~ROBOT_STATE_PITCH_VALID;
    EncodePose(&state, data);
    (void)Can_SubmitTx(ROBOT_LINK_PC_CAN_BUS, ROBOT_LINK_PC_POSE_STD_ID, data, 8u);
}

/* Watch 中的 g_auto_aim_latest 是队列唯一载荷，超时不会自动清空其中的字段。 */
int RobotLink_GetAutoAimTarget(RobotLinkAutoAimTarget_t *out)
{
    return s_auto_aim_queue && out && xQueuePeek(s_auto_aim_queue, out, 0u) == pdPASS;
}

/* 实际姿态与已解释模式→显示消息；不读取电机、重复零位换算或解释遥控通道。 */
static void SendUiState(uint32_t now_us)
{
    RobotState_t state = {0};
    OperatorCommand_t input;
    uint8_t data[8] = {0};
    uint32_t read_us;
    (void)RobotKinematics_GetOutput(&state);
    read_us = SystemTimebase_NowUs(); /* 来源可在本拍节拍之后到达。 */
    if ((state.valid_flags & ROBOT_STATE_YAW_JOINT_VALID) &&
        (uint32_t)(read_us - state.yaw_timestamp_us) < ROBOT_UI_TIMEOUT_US &&
        isfinite(state.yaw_joint_rad) && fabsf(state.yaw_joint_rad) <= ROBOT_LINK_PI)
    {
        PutI16(data, (int16_t)roundf(state.yaw_joint_rad * 1000.0f));
        data[4] |= ROBOT_UI_YAW_VALID;
    }
    if ((state.valid_flags & ROBOT_STATE_PITCH_VALID) &&
        (uint32_t)(read_us - state.pitch_timestamp_us) < ROBOT_UI_TIMEOUT_US &&
        isfinite(state.pitch_rad) && fabsf(state.pitch_rad) <= ROBOT_LINK_PI * 0.5f)
    {
        PutI16(data + 2, (int16_t)roundf(state.pitch_rad * 1000.0f));
        data[4] |= ROBOT_UI_PITCH_VALID;
    }
    if (OperatorCommand_GetOutput(&input) && (unsigned)input.mode <= OPERATOR_SPIN &&
        (uint32_t)(read_us - input.timestamp_us) < ROBOT_UI_TIMEOUT_US)
    {
        data[4] |= ROBOT_UI_MODE_VALID;
        data[5] = (uint8_t)input.mode;
    }
    if (Can_SubmitTx(ROBOT_LINK_BUS, ROBOT_LINK_UI_STATUS_STD_ID, data, 8u))
    {
        s_link_have_ui_tx = 1u;
        s_link_last_ui_us = now_us;
    }
}

/* 周期末只编码已生成的命令，提交CAN；不读取遥控、运行闭环或坐标旋转。 */
void RobotLink_Send(uint32_t now_us, int output_enabled)
{
    ChassisCommand_t command;
    uint8_t frame[8] = {0};
    if (s_auto_aim_queue && (!s_link_have_tx || (uint32_t)(now_us - s_link_last_tx_us) >= ROBOT_LINK_PC_POSE_PERIOD_US))
    {
        s_link_have_tx = 1u;
        s_link_last_tx_us = now_us;
        SendPose();
    }
    if (!s_link_have_ui_tx || (uint32_t)(now_us - s_link_last_ui_us) >= ROBOT_UI_PERIOD_US)
        SendUiState(now_us);
    ChassisCommand_GetOutput(&command);
    if (command.enabled && output_enabled)
    {
        frame[0] = ROBOT_LINK_FLAG_MOTION_ENABLE;
        PutI16(&frame[2], command.vx_mm_s);
        PutI16(&frame[4], command.vy_mm_s);
        PutI16(&frame[6], command.wz_mrad_s);
    }
    taskENTER_CRITICAL();
    ++g_robot_link_diag.submissions;
    taskEXIT_CRITICAL();
    if (!Can_SubmitTx(ROBOT_LINK_BUS, ROBOT_LINK_STD_ID, frame, 8u))
    {
        taskENTER_CRITICAL();
        ++g_robot_link_diag.rejected;
        taskEXIT_CRITICAL();
    }
}

/* 按需复制通信计数；运动结果只保存在底盘命令模块。 */
void RobotLink_GetDiag(RobotLinkDiag_t *out)
{
    if (!out) return;
    taskENTER_CRITICAL();
    *out = g_robot_link_diag;
    taskEXIT_CRITICAL();
}
