/* 底盘整机通信：接收运动命令，向云台转发裁判消息。 */
#include "robot_link.h"
#include "bytes.h"
#include "device/referee/referee_link.h"
#include "board/board_can.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

static uint32_t s_sent_mask, s_sent_timestamp[ROBOT_REFEREE_COUNT];
RobotLinkCommand_t g_chassis_command_latest;
RobotLinkRxDiag_t g_robot_link_diag;
static uint32_t s_command_sequence;
static uint8_t s_command_seen;
RobotLinkUiState_t g_robot_ui_latest;
static uint8_t s_have_ui;

/* 解码小端有符号16位命令，不依赖结构体打包和对齐。 */
static int16_t ReadCommandI16(const uint8_t *data)
{
    return (int16_t)Bytes_GetU16(data);
}

/* 控制拍开始读取0x100；仅合法新帧更新命令，非法帧不续期，电机失败也可接收。 */
static void ReceiveCommand(void)
{
    CanFrame_t frame;
    RobotLinkCommand_t *command = &g_chassis_command_latest;
    if (!Can_ReadLatest(ROBOT_LINK_BUS, ROBOT_LINK_STD_ID, &frame) ||
        (s_command_seen && frame.sequence == s_command_sequence)) return;
    s_command_seen = 1u;
    s_command_sequence = frame.sequence;
    ++g_robot_link_diag.frames;
    if (frame.dlc != ROBOT_LINK_DLC)
    {
        ++g_robot_link_diag.rejected_dlc;
        return;
    }
    if ((frame.data[0] & ROBOT_LINK_FLAG_RESERVED_MASK) || frame.data[1])
    {
        ++g_robot_link_diag.rejected_reserved;
        return;
    }
    command->vx_mm_s = (float)ReadCommandI16(&frame.data[2]);
    command->vy_mm_s = (float)ReadCommandI16(&frame.data[4]);
    command->wz_mrad_s = (float)ReadCommandI16(&frame.data[6]);
    command->rx_timestamp_us = frame.rx_timestamp_us;
    command->flags = frame.data[0];
    command->valid = 1u;
}

/* 每拍读取显示消息；独立于运动命令，坏帧不覆盖旧合法副本或续期。 */
static void ReceiveUiState(void)
{
    CanFrame_t frame;
    RobotLinkUiState_t state;
    int16_t yaw, pitch;
    if (!Can_ReadLatest(ROBOT_LINK_BUS, ROBOT_LINK_UI_STATUS_STD_ID, &frame) ||
        frame.dlc != 8u || (frame.data[4] & 0xF8u) || frame.data[5] > ROBOT_UI_SPIN ||
        frame.data[6] || frame.data[7]) return;
    yaw = ReadCommandI16(frame.data); pitch = ReadCommandI16(frame.data + 2);
    if (((frame.data[4] & ROBOT_UI_YAW_VALID) && (yaw < -3142 || yaw > 3142)) ||
        ((frame.data[4] & ROBOT_UI_PITCH_VALID) && (pitch < -1571 || pitch > 1571))) return;
    state.yaw_joint_rad = (frame.data[4] & ROBOT_UI_YAW_VALID) ? (float)yaw * 0.001f : 0.0f;
    state.pitch_rad = (frame.data[4] & ROBOT_UI_PITCH_VALID) ? (float)pitch * 0.001f : 0.0f;
    state.rx_timestamp_us = frame.rx_timestamp_us;
    state.flags = frame.data[4]; state.mode = frame.data[5];
    taskENTER_CRITICAL(); g_robot_ui_latest = state; s_have_ui = 1u; taskEXIT_CRITICAL();
}

/* 本拍先接运动命令和显示状态，再由各业务读取独立副本。 */
void RobotLink_Receive(void)
{
    ReceiveCommand();
    ReceiveUiState();
}

/* 显示消费者只复制结果，不取得CAN原始存储或运动控制权。 */
int RobotLink_GetUiState(RobotLinkUiState_t *out)
{
    if (!out || !s_have_ui) return 0;
    taskENTER_CRITICAL(); *out = g_robot_ui_latest; taskEXIT_CRITICAL();
    return 1;
}

/* 保留已读序号，只有新的合法帧能恢复运动指令。 */
void RobotLink_ExpireCommand(void)
{
    g_chassis_command_latest.valid = 0u;
}

/* 复制活动命令，读取不续期、不消费。 */
int RobotLink_GetCommand(RobotLinkCommand_t *out)
{
    if (!out) return 0;
    taskENTER_CRITICAL();
    *out = g_chassis_command_latest;
    taskEXIT_CRITICAL();
    return out->valid != 0u;
}

/* 按需复制接收统计，不经底盘控制或另建诊断缓存。 */
void RobotLink_GetRxDiag(RobotLinkRxDiag_t *out)
{
    if (!out) return;
    taskENTER_CRITICAL();
    *out = g_robot_link_diag;
    taskEXIT_CRITICAL();
}

/* IEEE754位模式显式写为小端，射击实测弹速保持float原值。 */
static void PutFloat(uint8_t *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    Bytes_PutU32(p, bits);
}

/* 只编码消息自身的字段；返回DLC，0表示该性能值不能用约定定点数表示。 */
static uint8_t EncodeReferee(const RefereeOutput_t *r, unsigned message, uint8_t *p)
{
    switch (message)
    {
    case ROBOT_REFEREE_STATUS:
        if (!isfinite(r->robot_status.bullet_speed_limit_m_s) ||
            r->robot_status.bullet_speed_limit_m_s < 0.0f || r->robot_status.bullet_speed_limit_m_s > 655.35f)
            return 0u;
        Bytes_PutU16(p, r->robot_status.cooling_per_s);
        Bytes_PutU16(p + 2, r->robot_status.heat_limit);
        Bytes_PutU16(p + 4, (uint16_t)(r->robot_status.bullet_speed_limit_m_s * 100.0f + 0.5f));
        p[6] = r->robot_status.power_output_flags & 7u;
        p[7] = r->robot_status.robot_id;
        return 8u;
    case ROBOT_REFEREE_HEAT:
        Bytes_PutU16(p, r->heat.buffer_energy_j);
        Bytes_PutU16(p + 2, r->heat.heat_17mm);
        Bytes_PutU16(p + 4, r->heat.heat_42mm);
        return 6u;
    case ROBOT_REFEREE_BUFF:
        p[0] = r->buff.recovery_percent;
        Bytes_PutU16(p + 1, r->buff.cooling_extra_per_s);
        p[3] = r->buff.defense_percent;
        p[4] = r->buff.vulnerability_percent;
        Bytes_PutU16(p + 5, r->buff.attack_percent);
        p[7] = r->buff.energy_flags;
        return 8u;
    case ROBOT_REFEREE_AMMO:
        Bytes_PutU16(p, r->ammo.allowance_17mm);
        Bytes_PutU16(p + 2, r->ammo.allowance_42mm);
        Bytes_PutU16(p + 4, r->ammo.gold);
        Bytes_PutU16(p + 6, r->ammo.fortress_allowance_17mm);
        return 8u;
    case ROBOT_REFEREE_SHOOT:
        p[0] = r->shoot.bullet_type;
        p[1] = r->shoot.shooter_id;
        p[2] = r->shoot.frequency_hz;
        PutFloat(p + 3, r->shoot.initial_speed_m_s);
        return 7u;
    case ROBOT_REFEREE_GAME:
        p[0] = (uint8_t)((r->game.type & 15u) | ((r->game.progress & 15u) << 4));
        Bytes_PutU16(p + 1, r->game.stage_remaining_s);
        return 3u;
    default:
        return 0u;
    }
}

/* 只在该类裁判消息到达后提交一次；不按控制频率反复发送旧值续期。 */
void RobotLink_Send(void)
{
    static const uint32_t masks[ROBOT_REFEREE_COUNT] = {
        REFEREE_RECEIVED_STATUS, REFEREE_RECEIVED_HEAT, REFEREE_RECEIVED_BUFF,
        REFEREE_RECEIVED_AMMO, REFEREE_RECEIVED_SHOOT, REFEREE_RECEIVED_GAME
    };
    RefereeOutput_t r;
    uint32_t timestamps[ROBOT_REFEREE_COUNT];
    unsigned i;
    if (!Referee_GetOutput(&r)) return;
    timestamps[0] = r.robot_status.timestamp_us;
    timestamps[1] = r.heat.timestamp_us;
    timestamps[2] = r.buff.timestamp_us;
    timestamps[3] = r.ammo.timestamp_us;
    timestamps[4] = r.shoot.timestamp_us;
    timestamps[5] = r.game.timestamp_us;
    for (i = 0u; i < ROBOT_REFEREE_COUNT; ++i)
    {
        uint8_t data[8] = {0}, dlc;
        if (!(r.received_mask & masks[i]) ||
            ((s_sent_mask & (1u << i)) && s_sent_timestamp[i] == timestamps[i])) continue;
        dlc = EncodeReferee(&r, i, data);
        if (dlc && Can_SubmitTx(ROBOT_LINK_REFEREE_BUS, ROBOT_LINK_REFEREE_BASE_ID + i, data, dlc))
        {
            s_sent_mask |= 1u << i;
            s_sent_timestamp[i] = timestamps[i];
        }
    }
}
