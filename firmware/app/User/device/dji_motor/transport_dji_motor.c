/* 大疆电机完整CAN收发：型号协议、反馈换算/发布及命令组提交。 */
#include "dji_motor.h"
#include "board/board_can.h"
#include <string.h>

#define DJI_TWO_PI 6.28318530718f
#define DJI_RAD_PER_RPM 0.10471975512f

/* 型号协议事实，与APP安装事实分开。 */
typedef struct
{
    uint16_t feedback_id_first;
    uint16_t control_id_low_voltage, control_id_high_voltage;
    uint16_t control_id_low_current, control_id_high_current;
    int16_t protocol_max_voltage, protocol_max_current;
    uint16_t angle_counts_per_rev;
    uint8_t max_esc_id, has_temperature;
} DjiMotorModelInfo_t;

/* 一帧反馈的原始量，只供本文件解码和换算。 */
typedef struct
{
    uint16_t angle_counts; /* 转子单圈计数，范围由型号模数规定 */
    int16_t speed_rpm;
    int16_t current_raw;
    uint8_t temperature_c;
} DjiMotorFeedbackRaw_t;

typedef struct
{
    uint8_t bus;
    uint16_t id;
} DjiMotorCanGroup_t;
static DjiMotor_t *const *s_motors;
static uint8_t s_motor_count, s_group_count;
static DjiMotorCanGroup_t s_groups[DJI_MOTOR_MAX_CAN_GROUPS];

/* 未列出的驱动模式填0，表示该型号不支持；型号与字段具名，避免表项顺序混淆。 */
static const DjiMotorModelInfo_t s_devices[DJI_MOTOR_MODEL_COUNT] = {
    [DJI_MOTOR_M3508_C620] = {
        .feedback_id_first = 0x201u,
        .control_id_low_current = 0x200u, .control_id_high_current = 0x1FFu,
        .protocol_max_current = 16384, .angle_counts_per_rev = 8192u,
        .max_esc_id = 8u, .has_temperature = 1u
    },
    [DJI_MOTOR_GM6020] = {
        .feedback_id_first = 0x205u,
        .control_id_low_voltage = 0x1FFu, .control_id_high_voltage = 0x2FFu,
        .control_id_low_current = 0x1FEu, .control_id_high_current = 0x2FEu,
        .protocol_max_voltage = 25000, .protocol_max_current = 16384,
        .angle_counts_per_rev = 8192u, .max_esc_id = 7u, .has_temperature = 1u
    },
    [DJI_MOTOR_M2006_C610] = {
        .feedback_id_first = 0x201u,
        .control_id_low_current = 0x200u, .control_id_high_current = 0x1FFu,
        .protocol_max_current = 10000, .angle_counts_per_rev = 8192u,
        .max_esc_id = 8u, .has_temperature = 0u
    }
};

/* 将实体ID和驱动模式换算为反馈ID、命令组和组内槽。 */
int DjiMotorTransport_GetCanAddress(DjiMotorModel_e model, uint8_t esc_id, DjiMotorDriveMode_e drive_mode,
                           uint16_t *rx_id, uint16_t *tx_id, uint8_t *slot, int16_t *limit)
{
    const DjiMotorModelInfo_t *device;
    uint16_t command_id;
    int16_t command_limit;
    if ((unsigned)model >= DJI_MOTOR_MODEL_COUNT || !rx_id || !tx_id || !slot || !limit)
        return 0;
    device = &s_devices[model];
    if (esc_id == 0u || esc_id > device->max_esc_id)
        return 0;
    if (drive_mode == DJI_MOTOR_DRIVE_CURRENT)
    {
        command_id = esc_id <= 4u ? device->control_id_low_current : device->control_id_high_current;
        command_limit = device->protocol_max_current;
    }
    else if (drive_mode == DJI_MOTOR_DRIVE_VOLTAGE)
    {
        command_id = esc_id <= 4u ? device->control_id_low_voltage : device->control_id_high_voltage;
        command_limit = device->protocol_max_voltage;
    }
    else
        return 0;
    if (command_id == 0u || command_limit == 0)
        return 0;
    *rx_id = (uint16_t)(device->feedback_id_first + esc_id - 1u);
    *tx_id = command_id;
    *slot = (uint8_t)((esc_id - 1u) % 4u);
    *limit = command_limit;
    return 1;
}

/* 写一个大端有符号16位字段。 */

static void PutI16Be(uint8_t *out, int16_t value)
{
    uint16_t raw = (uint16_t)value;

    out[0] = (uint8_t)((raw >> 8) & 0xFFu);
    out[1] = (uint8_t)(raw & 0xFFu);
}

/* 读取一个大端有符号16位字段。 */
static int16_t GetI16Be(const uint8_t *in)
{
    return (int16_t)(((uint16_t)in[0] << 8) | (uint16_t)in[1]);
}

/* 读取一个大端无符号16位字段。 */
static uint16_t GetU16Be(const uint8_t *in)
{
    return (uint16_t)(((uint16_t)in[0] << 8) | (uint16_t)in[1]);
}

/* 原样编码四个槽，限幅在实例控制中完成。 */
static void DjiMotorTransport_PackCommands(uint8_t out[8], const int16_t commands[4])
{
    uint8_t index;

    for (index = 0u; index < 4u; ++index)
    {
        /* 型号/模式与台架包线由绑定层限制；本层只保留 i16 的大端字节。 */
        PutI16Be(&out[index * 2u], commands[index]);
    }
}

/* 解码8字节反馈，不在协议层进行单位或减速比换算。 */
static void DjiMotorTransport_UnpackFeedback(const uint8_t in[8], DjiMotorFeedbackRaw_t *out)
{
    out->angle_counts  = GetU16Be(&in[0]);
    out->speed_rpm     = GetI16Be(&in[2]);
    out->current_raw   = GetI16Be(&in[4]);
    out->temperature_c = in[6];
}

/* 更新此实例最新反馈，允许重复解析；始终保留原CAN到达时间。 */
int DjiMotor_UpdateFeedback(DjiMotor_t *motor)
{
    CanFrame_t frame;
    const DjiMotorModelInfo_t *device;
    DjiMotorStateData_t *state;
    DjiMotorFeedbackRaw_t raw;
    int32_t delta;
    if (!motor || !motor->private_initialized ||
        !Can_ReadLatest(motor->private_config.bus, motor->private_rx_id, &frame) || frame.dlc != 8u)
        return 0;
    device = &s_devices[motor->private_config.model];
    DjiMotorTransport_UnpackFeedback(frame.data, &raw);
    if (raw.angle_counts >= device->angle_counts_per_rev)
        return 0;
    state = &motor->private_feedback_state;
    if (motor->private_have_encoder)
    {
        /* 相邻被解析样本转角应小于半圈；同一编码器值重复解析时delta=0。 */
        delta = (int32_t)raw.angle_counts - (int32_t)state->encoder_counts;
        if (delta > (int32_t)device->angle_counts_per_rev / 2)
            delta -= device->angle_counts_per_rev;
        else if (delta < -(int32_t)device->angle_counts_per_rev / 2)
            delta += device->angle_counts_per_rev;
        state->motor_position_counts += delta;
    }
    motor->private_have_encoder = 1u;
    state->encoder_counts = raw.angle_counts;
    state->rx_timestamp_us = frame.rx_timestamp_us;
    ++state->feedback_reads;
    state->motor_single_turn_rad = raw.angle_counts * (DJI_TWO_PI / device->angle_counts_per_rev);
    state->motor_position_rad = (float)state->motor_position_counts *
                                (DJI_TWO_PI / device->angle_counts_per_rev);
    state->motor_speed_rad_s = raw.speed_rpm * DJI_RAD_PER_RPM;
    state->current_raw = raw.current_raw;
    if (device->has_temperature)
    {
        state->temperature_c = raw.temperature_c;
        state->valid_mask |= DJI_MOTOR_STATE_VALID_TEMPERATURE;
    }
    if (motor->private_config.gear_ratio > 0.0f)
    {
        float scale = motor->private_config.direction / motor->private_config.gear_ratio;
        state->shaft_position_rad = state->motor_position_rad * scale - motor->private_config.shaft_zero_rad;
        state->shaft_speed_rad_s = state->motor_speed_rad_s * scale;
        state->valid_mask |= DJI_MOTOR_STATE_VALID_SHAFT;
    }
    (void)xQueueOverwrite(motor->private_state_queue, state);
    return 1;
}

/* 校验实例绑定并建立命令组列表，不分配RX路由。 */
int DjiMotor_ConfigureCanGroups(DjiMotor_t *const *motors, uint8_t count)
{
    DjiMotorCanGroup_t groups[DJI_MOTOR_MAX_CAN_GROUPS];
    uint8_t i, j, groups_used = 0u;
    memset(groups, 0, sizeof(groups));
    if (!motors || count == 0u || count > DJI_MOTOR_MAX_INSTANCES)
        return 0;
    for (i = 0u; i < count; ++i)
    {
        DjiMotor_t *motor = motors[i];
        if (!motor || !motor->private_initialized)
            return 0;
        for (j = 0u; j < i; ++j)
        {
            DjiMotor_t *other = motors[j];
            if (motor->private_config.bus == other->private_config.bus &&
                (motor->private_rx_id == other->private_rx_id ||
                 (motor->private_tx_id == other->private_tx_id &&
                  motor->private_command_slot == other->private_command_slot)))
                return 0;
        }
        for (j = 0u; j < groups_used; ++j)
            if (groups[j].bus == motor->private_config.bus && groups[j].id == motor->private_tx_id)
                break;
        if (j == groups_used)
        {
            uint8_t k, per_bus = 0u;
            for (k = 0u; k < groups_used; ++k)
                if (groups[k].bus == motor->private_config.bus)
                    ++per_bus;
            if (groups_used == DJI_MOTOR_MAX_CAN_GROUPS || per_bus == DJI_MOTOR_MAX_GROUPS_PER_BUS)
                return 0;
            groups[j].bus = motor->private_config.bus;
            groups[j].id = motor->private_tx_id;
            ++groups_used;
        }
    }
    /* 初始化时提交整张表；失败时不改变上一张有效表。列表及实例须为静态存储。 */
    memcpy(s_groups, groups, sizeof(groups));
    s_group_count = groups_used;
    s_motors = motors;
    s_motor_count = count;
    return 1;
}
/* 各实例算完后组帧，提交公共CAN队列，不等待硬件。 */
int DjiMotor_SubmitCanGroups(uint8_t bus, int output_enabled)
{
    uint8_t i, j, data[8];
    int accepted = 1;
    if (bus < 1u || bus > 2u || !s_motors)
        return 0;
    for (i = 0u; i < s_group_count; ++i)
    {
        int16_t commands[4] = {0};
        if (s_groups[i].bus != bus)
            continue;
        for (j = 0u; j < s_motor_count; ++j)
        {
            DjiMotor_t *motor = s_motors[j];
            if (motor->private_config.bus == bus && motor->private_tx_id == s_groups[i].id)
                commands[motor->private_command_slot] =
                    output_enabled ? motor->private_output.command_after_power_limit_raw : 0;
        }
        DjiMotorTransport_PackCommands(data, commands);
        if (!Can_SubmitTx(bus, s_groups[i].id, data, 8u))
            accepted = 0;
    }
    return accepted;
}
