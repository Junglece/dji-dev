/* 达妙MIT、原生位置速度及原生速度收发，统一反馈和启停。
 * 协议核对来源：BNGU-BJ/dm-dev c737370354fb733beb1bc3be3f4eed8507bf7237
 * user/dev/dm/src/dm_protocol.c；本实现使用本工程Board及官方静态队列。 */
#include "dm_motor.h"
#include "board/board_can.h"
#include "bytes.h"
#include <math.h>
#include <string.h>

#define DM_MOTOR_MANAGEMENT_ID 0x7FFu

/* 启动时占用装配位；静态实例的绑定在运行期间保持。 */
static DmMotor_t *s_slot_owners[CAN_BUS_COUNT][DM_CAN_SLOT_COUNT];

/* 台架只读查询可按原始ESC_ID访问未改号的电调。 */
static int IsControlAddressValid(uint8_t bus, uint16_t command_id)
{
    return bus < CAN_BUS_COUNT && command_id > 0u && command_id < DM_MOTOR_MANAGEMENT_ID;
}

/* 将有限物理值裁剪并量化；量程由初始化校验，字段仅使用12/16bit。 */
static uint16_t Encode(float value, float low, float high, uint16_t max_raw)
{
    if (value <= low) return 0u;
    if (value >= high) return max_raw;
    return (uint16_t)(((value - low) / (high - low)) * max_raw + 0.5f);
}

/* 固定位宽原值换算为协议物理量。 */
static float Decode(uint16_t raw, float range, uint16_t max_raw)
{
    return ((float)raw / max_raw) * (2.0f * range) - range;
}

/* 五参数编码为MIT的16+12+12+12+12bit，不发送。 */
static void PackMit(const DmMotorMit_t *target, const DmMotorRange_t *range, uint8_t out[8])
{
    uint16_t position = Encode(target->position_rad, -range->position_rad, range->position_rad, 65535u);
    uint16_t speed = Encode(target->speed_rad_s, -range->speed_rad_s, range->speed_rad_s, 4095u);
    uint16_t kp = Encode(target->kp, 0.0f, DM_MOTOR_KP_MAX, 4095u);
    uint16_t kd = Encode(target->kd, 0.0f, DM_MOTOR_KD_MAX, 4095u);
    uint16_t torque = Encode(target->feedforward_torque_nm, -range->torque_nm, range->torque_nm, 4095u);
    /* 前七字节全FF且末字节落入特殊指令区时，将Kd降低一个编码步长。 */
    if (position == 65535u && speed == 4095u && kp == 4095u && kd == 4095u && torque >= 0x0FFBu)
        --kd;
    out[0] = (uint8_t)(position >> 8);
    out[1] = (uint8_t)position;
    out[2] = (uint8_t)(speed >> 4);
    out[3] = (uint8_t)((speed << 4) | (kp >> 8));
    out[4] = (uint8_t)kp;
    out[5] = (uint8_t)(kd >> 4);
    out[6] = (uint8_t)((kd << 4) | (torque >> 8));
    out[7] = (uint8_t)torque;
}

/* 原生目标采用float32小端；通过字节复制提取位模式。 */
static void PutFloatLe(uint8_t out[4], float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    Bytes_PutU32(out, bits);
}

/* 正量程须有限且正负区间可用float表示。 */
static int IsRangeValid(float range)
{
    return isfinite(range) && range > 0.0f && isfinite(2.0f * range);
}

/* 装配位唯一，初始化成功后登记。失败不会占用地址。 */
int DmMotor_Init(DmMotor_t *motor, const DmMotorConfig_t *config)
{
    DmMotorRequest_t request = {0};
    DmMotor_t **owner;
    unsigned bus, slot;

    if (!motor || !config || config->bus >= CAN_BUS_COUNT ||
        config->slot >= DM_CAN_SLOT_COUNT ||
        (config->mode != DM_MOTOR_MODE_MIT && config->mode != DM_MOTOR_MODE_POSITION_SPEED &&
         config->mode != DM_MOTOR_MODE_SPEED) ||
        !IsRangeValid(config->range.position_rad) || !IsRangeValid(config->range.speed_rad_s) ||
        !IsRangeValid(config->range.torque_nm))
        return 0;

    owner = &s_slot_owners[config->bus][config->slot];
    if (*owner)
        return 0;
    for (bus = 0u; bus < CAN_BUS_COUNT; ++bus)
        for (slot = 0u; slot < DM_CAN_SLOT_COUNT; ++slot)
            if (s_slot_owners[bus][slot] == motor)
                return 0;

    memset(motor, 0, sizeof(*motor));
    motor->private_config = *config;
    motor->private_request_queue = xQueueCreateStatic(1u, sizeof(request),
        motor->private_request_storage, &motor->private_request_queue_buffer);
    motor->private_state_queue = xQueueCreateStatic(1u, sizeof(DmMotorState_t),
        motor->private_state_storage, &motor->private_state_queue_buffer);
    if (!motor->private_request_queue || !motor->private_state_queue ||
        xQueueOverwrite(motor->private_request_queue, &request) != pdPASS)
    {
        memset(motor, 0, sizeof(*motor));
        return 0;
    }
    *owner = motor;
    return 1;
}

/* 固定模式须与电调一致；运行时setter只更新相应模式的目标。 */
static int IsConfiguredFor(const DmMotor_t *motor, DmMotorMode_e mode)
{
    return motor && motor->private_request_queue && motor->private_config.mode == mode;
}

/* 完整MIT请求按值发布。 */
int DmMotor_SetMit(DmMotor_t *motor, const DmMotorMit_t *target)
{
    DmMotorRequest_t request = {0};
    if (!IsConfiguredFor(motor, DM_MOTOR_MODE_MIT) || !target ||
        !isfinite(target->position_rad) || !isfinite(target->speed_rad_s) ||
        !isfinite(target->kp) || !isfinite(target->kd) || !isfinite(target->feedforward_torque_nm))
        return 0;
    request.enabled = 1u;
    request.target.mit = *target;
    return xQueueOverwrite(motor->private_request_queue, &request) == pdPASS;
}

/* 原生位置速度模式发送位置和正的速度上限，机构包线由Service决定。 */
int DmMotor_SetPosition(DmMotor_t *motor, float position_rad, float max_speed_rad_s)
{
    DmMotorRequest_t request = {0};
    if (!IsConfiguredFor(motor, DM_MOTOR_MODE_POSITION_SPEED) ||
        !isfinite(position_rad) || !isfinite(max_speed_rad_s) || max_speed_rad_s <= 0.0f)
        return 0;
    request.enabled = 1u;
    request.target.position.position_rad = position_rad;
    request.target.position.max_speed_rad_s = max_speed_rad_s;
    return xQueueOverwrite(motor->private_request_queue, &request) == pdPASS;
}

/* 原生速度模式发送有符号速度，0表示零速闭环。 */
int DmMotor_SetSpeed(DmMotor_t *motor, float speed_rad_s)
{
    DmMotorRequest_t request = {0};
    if (!IsConfiguredFor(motor, DM_MOTOR_MODE_SPEED) || !isfinite(speed_rad_s))
        return 0;
    request.enabled = 1u;
    request.target.speed_rad_s = speed_rad_s;
    return xQueueOverwrite(motor->private_request_queue, &request) == pdPASS;
}

/* 整项发布失能请求，不保存另一份模式或目标缓存。 */
void DmMotor_Disable(DmMotor_t *motor)
{
    DmMotorRequest_t request = {0};
    if (motor && motor->private_request_queue)
        (void)xQueueOverwrite(motor->private_request_queue, &request);
}

/* 请求电调回传状态；不改变实例请求、使能或电调参数。 */
int DmMotor_RequestFeedback(uint8_t bus, uint16_t command_id)
{
    const uint8_t frame[8] = { (uint8_t)command_id, (uint8_t)(command_id >> 8), 0xCCu };
    return IsControlAddressValid(bus, command_id) &&
           Can_SubmitTx(bus, DM_MOTOR_MANAGEMENT_ID, frame, sizeof(frame));
}

/* 读取、核对内嵌电机ID、解码并发布完整反馈；不改电调零点。 */
int DmMotor_UpdateFeedback(DmMotor_t *motor)
{
    CanFrame_t frame;
    DmMotorState_t state;
    const DmMotorRange_t *range;
    uint16_t position, speed, torque;
    if (!motor || !motor->private_state_queue ||
        !Can_ReadLatest(motor->private_config.bus, DM_CAN_MST_ID(motor->private_config.slot), &frame) ||
        frame.dlc != 8u || (frame.data[0] & 0x0Fu) != (DM_CAN_ESC_ID(motor->private_config.slot) & 0x0Fu))
        return 0;
    range = &motor->private_config.range;
    position = (uint16_t)(((uint16_t)frame.data[1] << 8) | frame.data[2]);
    speed = (uint16_t)(((uint16_t)frame.data[3] << 4) | (frame.data[4] >> 4));
    torque = (uint16_t)(((uint16_t)(frame.data[4] & 0x0Fu) << 8) | frame.data[5]);
    state.rx_timestamp_us = frame.rx_timestamp_us;
    state.position_rad = Decode(position, range->position_rad, 65535u);
    state.speed_rad_s = Decode(speed, range->speed_rad_s, 4095u);
    state.torque_nm = Decode(torque, range->torque_nm, 4095u);
    state.status = (uint8_t)(frame.data[0] >> 4);
    state.mos_temperature_c = frame.data[6];
    state.coil_temperature_c = frame.data[7];
    (void)xQueueOverwrite(motor->private_state_queue, &state);
    return 1;
}

/* 启停和目标使用同一模式ID；使能回包确认后才提交目标。 */
int DmMotor_Submit(DmMotor_t *motor, uint32_t now_us, int output_enabled)
{
    DmMotorRequest_t request;
    DmMotorState_t state;
    const DmMotorConfig_t *config;
    uint8_t frame[8], command = 0xFDu, dlc = 8u;
    if (!DmMotor_GetRequest(motor, &request)) return 0;
    config = &motor->private_config;
    if (output_enabled && request.enabled && DmMotor_GetState(motor, &state) &&
        (uint32_t)(now_us - state.rx_timestamp_us) < DM_MOTOR_FEEDBACK_TIMEOUT_US)
    {
        if (state.status == DM_MOTOR_STATUS_ENABLED) command = 0u;
        if (state.status == DM_MOTOR_STATUS_DISABLED) command = 0xFCu;
    }
    if (command)
    {
        memset(frame, 0xFF, sizeof(frame));
        frame[7] = command;
    }
    else if (config->mode == DM_MOTOR_MODE_POSITION_SPEED)
    {
        PutFloatLe(frame, request.target.position.position_rad);
        PutFloatLe(frame + 4, request.target.position.max_speed_rad_s);
    }
    else if (config->mode == DM_MOTOR_MODE_SPEED)
    {
        PutFloatLe(frame, request.target.speed_rad_s);
        dlc = 4u;
    }
    else
        PackMit(&request.target.mit, &config->range, frame);
    return Can_SubmitTx(config->bus, DM_CAN_ESC_ID(config->slot) + config->mode, frame, dlc);
}

/* 请求队列是活动目标的唯一保存位置。 */
int DmMotor_GetRequest(DmMotor_t *motor, DmMotorRequest_t *out)
{
    return motor && motor->private_request_queue && out &&
           xQueuePeek(motor->private_request_queue, out, 0u) == pdPASS;
}

/* 返回反馈副本；成功仅说明有过匹配反馈，不代替年龄或状态判断。 */
int DmMotor_GetState(DmMotor_t *motor, DmMotorState_t *out)
{
    return motor && motor->private_state_queue && out &&
           xQueuePeek(motor->private_state_queue, out, 0u) == pdPASS;
}
