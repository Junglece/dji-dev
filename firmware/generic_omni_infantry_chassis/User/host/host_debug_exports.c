/* 本底盘的变量目录、同拍观测与功率参数写入适配。 */
#include "host_debug_exports.h"
#include "host_debug.h"
#include "chassis_control.h"
#include "robot_link.h"

enum
{
    IDX_CHASSIS_INIT_RESULT, IDX_CHASSIS_SCALE,
    IDX_LINK_VX, IDX_LINK_VY, IDX_LINK_WZ, IDX_LINK_FLAGS,
    IDX_LINK_RX_FRAMES, IDX_LINK_REJECTED, IDX_LINK_AGE_MS,
    IDX_MOTOR_BEGIN, /* 每台7项：在线、解析次数、速度、目标、最终命令、温度、限前命令。 */
    IDX_POWER_LIMIT = IDX_MOTOR_BEGIN + 7u * CHASSIS_WHEEL_COUNT,
    IDX_POWER_ENABLED, IDX_POWER_REQUESTED, IDX_POWER_APPLIED, IDX_POWER_SCALE,
    IDX_POWER_LIMITED, IDX_POWER_FEASIBLE, IDX_POWER_ONLINE, IDX_POWER_VALID,
    IDX_COUNT
};

/* 只将预算写给底盘所有者，不修改目标或输出权限。 */
static int WritePowerLimit(uint32_t bits)
{
    float value;
    memcpy(&value, &bits, sizeof(value));
    return ChassisControl_SetPowerLimit(value);
}

/* F32开关只接受精确0/1，不能把NaN或小数转换成启用位。 */
static int WritePowerEnabled(uint32_t bits)
{
    float value;
    memcpy(&value, &bits, sizeof(value));
    if (value != 0.0f && value != 1.0f) return 0;
    return ChassisControl_SetPowerLimitEnabled(value == 1.0f);
}

/* 同类型状态统一按F32数值编码，计数不是直接复制整数位模式。 */
static void CaptureFloat(uint32_t *bits, uint64_t *valid, uint8_t index, float value)
{
    memcpy(&bits[index], &value, sizeof(value));
    *valid |= (uint64_t)1u << index;
}

static HostDebugExport_t s_exports[IDX_COUNT] =
{
    {{0x0C01u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "chassis.init_result", "1"}, 0},
    {{0x0C02u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "chassis.scale", "1"}, 0},
    {{0x0D01u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "link.vx_mm_s", "mm/s"}, 0},
    {{0x0D02u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "link.vy_mm_s", "mm/s"}, 0},
    {{0x0D03u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "link.wz_mrad_s", "mrad/s"}, 0},
    {{0x0D04u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "link.flags", "1"}, 0},
    {{0x0D05u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "link.rx_frames", "1"}, 0},
    {{0x0D06u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "link.rejected", "1"}, 0},
    {{0x0D07u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "link.age_ms", "ms"}, 0},
    {{0xE01u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m1.online", "1"}, 0},
    {{0xE08u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m1.feedback_reads", "1"}, 0},
    {{0xE03u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m1.speed_rad_s", "rad/s"}, 0},
    {{0xE04u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m1.target_rad_s", "rad/s"}, 0},
    {{0xE05u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m1.command_raw", "raw"}, 0},
    {{0xE06u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m1.temperature_c", "C"}, 0},
    {{0xE07u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m1.requested_command", "raw"}, 0},
    {{0xE11u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m2.online", "1"}, 0},
    {{0xE18u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m2.feedback_reads", "1"}, 0},
    {{0xE13u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m2.speed_rad_s", "rad/s"}, 0},
    {{0xE14u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m2.target_rad_s", "rad/s"}, 0},
    {{0xE15u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m2.command_raw", "raw"}, 0},
    {{0xE16u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m2.temperature_c", "C"}, 0},
    {{0xE17u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m2.requested_command", "raw"}, 0},
    {{0xE21u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m3.online", "1"}, 0},
    {{0xE28u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m3.feedback_reads", "1"}, 0},
    {{0xE23u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m3.speed_rad_s", "rad/s"}, 0},
    {{0xE24u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m3.target_rad_s", "rad/s"}, 0},
    {{0xE25u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m3.command_raw", "raw"}, 0},
    {{0xE26u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m3.temperature_c", "C"}, 0},
    {{0xE27u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m3.requested_command", "raw"}, 0},
    {{0xE31u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m4.online", "1"}, 0},
    {{0xE38u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m4.feedback_reads", "1"}, 0},
    {{0xE33u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m4.speed_rad_s", "rad/s"}, 0},
    {{0xE34u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m4.target_rad_s", "rad/s"}, 0},
    {{0xE35u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m4.command_raw", "raw"}, 0},
    {{0xE36u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m4.temperature_c", "C"}, 0},
    {{0xE37u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "m4.requested_command", "raw"}, 0},
    {{0x0C10u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "power.limit_w", "W"}, WritePowerLimit},
    {{0x0C11u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "power.enabled", "1"}, WritePowerEnabled},
    {{0x0C12u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "power.requested_w", "W"}, 0},
    {{0x0C13u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "power.applied_w", "W"}, 0},
    {{0x0C14u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "power.scale", "1"}, 0},
    {{0x0C15u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "power.limited", "1"}, 0},
    {{0x0C16u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "power.feasible", "1"}, 0},
    {{0x0C17u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "power.online_count", "1"}, 0},
    {{0x0C18u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "power.valid", "1"}, 0},
};

/* 一次Capture每来源取一份副本，未在线的速度/温度不冒充有效零值。 */
static uint64_t HostDebugExports_Capture(uint32_t now_us, uint32_t *bits)
{
    uint64_t valid = 0u;
    ChassisControlDiag_t cd;
    RobotLinkCommand_t command;
    RobotLinkRxDiag_t link;
    ChassisPowerConfig_t config;
    ChassisMotorView_t mv;
    uint8_t i;
    (void)now_us;
    memset(bits, 0, sizeof(uint32_t) * IDX_COUNT);
    CaptureFloat(bits, &valid, IDX_CHASSIS_INIT_RESULT, (float)ChassisControl_InitResult());
    ChassisControl_GetDiag(&cd);
    (void)RobotLink_GetCommand(&command);
    RobotLink_GetRxDiag(&link);
    CaptureFloat(bits, &valid, IDX_CHASSIS_SCALE, cd.scale);
    if (command.valid)
    {
        CaptureFloat(bits, &valid, IDX_LINK_VX, command.vx_mm_s);
        CaptureFloat(bits, &valid, IDX_LINK_VY, command.vy_mm_s);
        CaptureFloat(bits, &valid, IDX_LINK_WZ, command.wz_mrad_s);
        CaptureFloat(bits, &valid, IDX_LINK_FLAGS, (float)command.flags);
        CaptureFloat(bits, &valid, IDX_LINK_AGE_MS, cd.age_ms);
    }
    CaptureFloat(bits, &valid, IDX_LINK_RX_FRAMES, (float)link.frames);
    CaptureFloat(bits, &valid, IDX_LINK_REJECTED, (float)(link.rejected_dlc + link.rejected_reserved));
    for (i = 0u; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        uint8_t base = (uint8_t)(IDX_MOTOR_BEGIN + 7u * i);
        if (!ChassisControl_GetMotorView(i, &mv)) continue;
        CaptureFloat(bits, &valid, base, (float)mv.online);
        if (mv.feedback_valid)
        {
            CaptureFloat(bits, &valid, base + 1u, (float)mv.feedback_reads);
            CaptureFloat(bits, &valid, base + 2u, mv.meas_speed_rad_s);
        }
        CaptureFloat(bits, &valid, base + 3u, mv.target_rotor_rad_s);
        CaptureFloat(bits, &valid, base + 4u, mv.command_raw);
        if (mv.temperature_valid)
            CaptureFloat(bits, &valid, base + 5u, mv.temperature_c);
        CaptureFloat(bits, &valid, base + 6u, mv.requested_command_raw);
    }
    ChassisControl_GetPowerConfig(&config);
    CaptureFloat(bits, &valid, IDX_POWER_LIMIT, config.limit_w);
    CaptureFloat(bits, &valid, IDX_POWER_ENABLED, (float)config.enabled);
    CaptureFloat(bits, &valid, IDX_POWER_ONLINE, (float)cd.power.online_count);
    CaptureFloat(bits, &valid, IDX_POWER_VALID, (float)cd.power.valid);
    if (cd.power.valid)
    {
        CaptureFloat(bits, &valid, IDX_POWER_REQUESTED, cd.power.requested_w);
        CaptureFloat(bits, &valid, IDX_POWER_APPLIED, cd.power.applied_w);
        CaptureFloat(bits, &valid, IDX_POWER_SCALE, cd.power.scale);
        CaptureFloat(bits, &valid, IDX_POWER_LIMITED, (float)(cd.power.scale < 1.0f));
        CaptureFloat(bits, &valid, IDX_POWER_FEASIBLE, (float)cd.power.feasible);
    }
    return valid;
}

/* 默认与范围取同源配置，通用主机按目录自动建表。 */
int HostDebugExports_Init(void)
{
    s_exports[IDX_POWER_LIMIT].descriptor.default_bits = ProtoDebug_FloatBits(CHASSIS_POWER_LIMIT_W);
    s_exports[IDX_POWER_LIMIT].descriptor.min_bits = ProtoDebug_FloatBits(0.0f);
    s_exports[IDX_POWER_LIMIT].descriptor.max_bits = ProtoDebug_FloatBits(CHASSIS_POWER_LIMIT_MAX_W);
    s_exports[IDX_POWER_ENABLED].descriptor.default_bits = ProtoDebug_FloatBits((float)CHASSIS_POWER_LIMIT_ENABLED);
    s_exports[IDX_POWER_ENABLED].descriptor.min_bits = ProtoDebug_FloatBits(0.0f);
    s_exports[IDX_POWER_ENABLED].descriptor.max_bits = ProtoDebug_FloatBits(1.0f);
    return HostDebug_Init(s_exports, (uint16_t)IDX_COUNT, HostDebugExports_Capture);
}
