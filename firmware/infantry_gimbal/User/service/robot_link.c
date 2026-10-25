/* 整机板间通信：底盘运动命令、对小电脑姿态发送和目标接收。 */
#include "robot_link.h"
#include "robot_kinematics.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "device/dbus/dbus.h"
#include "board/board_can.h"
#include "gimbal_control.h"
#include "gimbal_control_config.h"
#include "system_timebase_1mhz.h"
#include "task.h"
#include <math.h>

#define ROBOT_LINK_TWO_PI 6.28318530718f
#define ROBOT_LINK_PI     3.14159265359f
#define ROBOT_LINK_RAD_PER_CDEG 0.000174532925199f

static RobotLinkDiag_t s_diag;
static StaticQueue_t s_target_queue_control;
static uint8_t s_target_storage[sizeof(RobotLinkTarget_t)];
static QueueHandle_t s_target_queue;
static uint32_t s_rx_sequence, s_last_tx_us;
static uint8_t s_have_rx, s_have_tx;

/* 死区外线性归一化到±1，中心为0。 */
static float StickNorm(int16_t value, int16_t deadband)
{
    float span = (float)(DBUS_CHANNEL_RANGE - deadband);
    if (value > deadband) return (float)(value - deadband) / span;
    if (value < -deadband) return (float)(value + deadband) / span;
    return 0.0f;
}

/* 有符号最短差(-pi,pi]；关节角只用于旋转，取mod 2pi即可。 */
static float WrapSigned(float angle)
{
    angle = fmodf(angle, ROBOT_LINK_TWO_PI);
    if (angle > ROBOT_LINK_PI) angle -= ROBOT_LINK_TWO_PI;
    if (angle < -ROBOT_LINK_PI) angle += ROBOT_LINK_TWO_PI;
    return angle;
}

/* 把线上速度值限于有符号16位可表示范围。 */
static int16_t ClampI16(float v)
{
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)v;
}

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

/* 无目标帧发布无效结果；有效目标要求角度在约定范围且距离大于0。 */
static int DecodeTarget(const uint8_t *data, uint8_t dlc,
    uint32_t rx_timestamp_us, RobotLinkTarget_t *out)
{
    RobotLinkTarget_t result = {0};
    int32_t yaw, pitch;
    uint16_t distance;
    if (!data || !out || dlc != 8u || (data[6] & 0xFEu) || data[7]) return 0;
    result.rx_timestamp_us = rx_timestamp_us;
    if (data[6] & 1u)
    {
        yaw = GetI16(data);
        pitch = GetI16(data + 2);
        distance = GetU16(data + 4);
        if (yaw < -18000 || yaw >= 18000 || pitch < -9000 || pitch > 9000 || !distance)
            return 0;
        result.yaw_rad = (float)yaw * ROBOT_LINK_RAD_PER_CDEG;
        result.pitch_rad = (float)pitch * ROBOT_LINK_RAD_PER_CDEG;
        result.distance_m = (float)distance * 0.001f;
        result.valid = 1u;
    }
    *out = result;
    return 1;
}

/* 创建小电脑目标结果队列；底盘发送不依赖此队列。 */
int RobotLink_Init(void)
{
    if (s_target_queue) return 0;
    s_target_queue = xQueueCreateStatic(1u, sizeof(RobotLinkTarget_t),
                                        s_target_storage, &s_target_queue_control);
    if (!s_target_queue) return 0;
    return 1;
}

/* 每个原始版本最多解析一次；发布目标不改变任何运动状态。 */
static void PollTarget(void)
{
    CanFrame_t frame;
    RobotLinkTarget_t target;
    if (!Can_ReadLatest(ROBOT_LINK_PC_CAN_BUS, ROBOT_LINK_PC_TARGET_STD_ID, &frame) ||
        frame.bus != ROBOT_LINK_PC_CAN_BUS || frame.std_id != ROBOT_LINK_PC_TARGET_STD_ID ||
        (s_have_rx && frame.sequence == s_rx_sequence)) return;
    s_have_rx = 1u;
    s_rx_sequence = frame.sequence;
    if (DecodeTarget(frame.data, frame.dlc, frame.rx_timestamp_us, &target))
        (void)xQueueOverwrite(s_target_queue, &target);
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

/* 多消费者读取副本；目标是否过期由使用目标的消费者决定。 */
int RobotLink_GetTarget(RobotLinkTarget_t *out)
{
    return s_target_queue && out && xQueuePeek(s_target_queue, out, 0u) == pdPASS;
}

/* 本拍：读左摇杆(云台系) + yaw关节角 -> 旋到底盘本体系 -> 提交一帧。 */
static void SendChassisCommand(int output_enabled)
{
    DbusOutput_t input;
    DjiMotorStateData_t yaw_state;
    GimbalControlStatus_t yaw;
    uint8_t frame[8];
    float stick_vx, stick_vy, delta = 0.0f;
    int16_t vx = 0, vy = 0, wz = 0, joint_mrad = 0;
    uint8_t flags = 0u, valid, mode = GIMBAL_CONTROL_STOP;

    GimbalControl_GetStatus(&yaw);
    valid = (uint8_t)((Dbus_GetOutput(&input) ? 1 : 0) && output_enabled &&
                      (input.switch_right == DBUS_SWITCH_UP || input.switch_right == DBUS_SWITCH_MIDDLE) &&
                      (uint32_t)(SystemTimebase_NowUs() - input.timestamp_us) < DBUS_INPUT_TIMEOUT_US &&
                      GimbalControl_GetYawState(&yaw_state) &&
                      (uint32_t)(SystemTimebase_NowUs() - yaw_state.rx_timestamp_us) <
                          DJI_MOTOR_FEEDBACK_TIMEOUT_US &&
                      (input.switch_right != DBUS_SWITCH_MIDDLE || (yaw.mode != GIMBAL_CONTROL_STOP)));
    if (valid != 0u)
    {
        float wheel, length_squared;
        mode = input.switch_right == DBUS_SWITCH_UP ? GIMBAL_CONTROL_FREE : (uint8_t)yaw.mode;
        delta = WrapSigned(yaw_state.motor_single_turn_rad - YAW_FORWARD_RAD);
        joint_mrad = ClampI16(delta * 1000.0f);
        /* 左杆ch3前后、ch2左右，先形成云台系前正/左正的归一化输入。 */
        stick_vx = StickNorm(input.channel[3], GIMBAL_TRANSLATION_DEADBAND) *
                   GIMBAL_VX_DIRECTION;
        stick_vy = StickNorm(input.channel[2], GIMBAL_TRANSLATION_DEADBAND) *
                   GIMBAL_VY_DIRECTION;
        /* 单位圆外同比缩小，防止斜推更快；圆内保留小幅输入，不强制变满速。 */
        length_squared = stick_vx * stick_vx + stick_vy * stick_vy;
        if (length_squared > 1.0f)
        {
            float scale = 1.0f / sqrtf(length_squared);
            stick_vx *= scale;
            stick_vy *= scale;
        }
        stick_vx *= (float)GIMBAL_TRANSLATION_MAX_MM_S;
        stick_vy *= (float)GIMBAL_TRANSLATION_MAX_MM_S;
        /* 正交旋转保持合速度大小，再编码成底盘坐标系命令。 */
        vx = ClampI16(stick_vx * cosf(delta) - stick_vy * sinf(delta));
        vy = ClampI16(stick_vx * sinf(delta) + stick_vy * cosf(delta));
        wheel = StickNorm(input.wheel, GIMBAL_TRANSLATION_DEADBAND);
        /* 自由/小陀螺用波轮；中档回中时使用GimbalControl的实际夹角追随速度。 */
        wz = ClampI16(wheel *
                      GIMBAL_WZ_DIRECTION * (float)GIMBAL_SPIN_MAX_MRAD_S);
        if (mode == GIMBAL_CONTROL_FOLLOW)
            wz = ClampI16(yaw.chassis_wz_rad_s * 1000.0f);
        flags = ROBOT_LINK_FLAG_MOTION_ENABLE;
    }
    frame[0] = flags;
    frame[1] = 0u;
    PutI16(&frame[2], vx);
    PutI16(&frame[4], vy);
    PutI16(&frame[6], wz);
    if (Can_SubmitTx(ROBOT_LINK_BUS, ROBOT_LINK_STD_ID, frame, 8u) == 0)
    {
        taskENTER_CRITICAL();
        s_diag.rejected += 1u;
        taskEXIT_CRITICAL();
    }
    taskENTER_CRITICAL();
    s_diag.submissions += 1u;
    s_diag.vx_mm_s = vx;
    s_diag.vy_mm_s = vy;
    s_diag.wz_mrad_s = wz;
    s_diag.joint_mrad = joint_mrad;
    s_diag.flags = flags;
    s_diag.mode = mode;
    taskEXIT_CRITICAL();
}


/* 每拍收目标、按200Hz发送姿态，再提交本拍底盘命令；不运行运动控制。 */
void RobotLink_Step(uint32_t now_us, int output_enabled)
{
    if (s_target_queue)
    {
        PollTarget();
        if (!s_have_tx || (uint32_t)(now_us - s_last_tx_us) >= ROBOT_LINK_PC_POSE_PERIOD_US)
        {
            s_have_tx = 1u;
            s_last_tx_us = now_us;
            SendPose();
        }
    }
    SendChassisCommand(output_enabled);
}
/* 复制板间发送观测，不提交CAN或修改运动目标。 */
void RobotLink_GetDiag(RobotLinkDiag_t *out)
{
    if (out == 0) return;
    taskENTER_CRITICAL();
    *out = s_diag;
    taskEXIT_CRITICAL();
}

