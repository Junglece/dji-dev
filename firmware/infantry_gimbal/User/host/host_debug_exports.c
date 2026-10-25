/* 本APP的变量导出目录和只读取样/所有者写入适配。 */
#include "host_debug_exports.h"
#include "host_debug.h"
#include "device/bmi088/bmi088.h"
#include "gimbal_control.h"
#include "gimbal_control_config.h"
#include "robot_link.h"
#include "system_timebase_1mhz.h"

#define RAD_TO_DEG 57.2957795131f

/* 观测和参数按本APP所有者导出；索引与描述表及Capture一致。 */
enum
{
    IDX_GYRO_X, IDX_GYRO_Y, IDX_GYRO_Z,
    IDX_YAW_POSITION, IDX_YAW_SPEED, IDX_YAW_TARGET_SPEED, IDX_YAW_TARGET_POSITION,
    IDX_PITCH_POSITION, IDX_PITCH_SPEED, IDX_PITCH_TARGET_SPEED, IDX_PITCH_TARGET_POSITION,
    IDX_PITCH_SPEED_KP, IDX_PITCH_POSITION_KP,
    IDX_ACCEL_X, IDX_ACCEL_Y, IDX_ACCEL_Z,
    IDX_IMU_YAW,
    IDX_YAW_IMU_SPEED_KP, IDX_YAW_IMU_SPEED_KI, IDX_YAW_IMU_SPEED_KD,
    IDX_YAW_IMU_POSITION_KP, IDX_YAW_IMU_POSITION_KI, IDX_YAW_IMU_POSITION_KD,
    IDX_LINK_VX, IDX_LINK_VY, IDX_LINK_WZ, IDX_LINK_FLAGS, IDX_LINK_TX, IDX_LINK_REJECTED, IDX_LINK_JOINT,
    IDX_LINK_MODE, IDX_FOLLOW_KP, IDX_FOLLOW_KD,
    IDX_COUNT
};

/* 还原协议浮点值后交给应用所有者，NaN/Inf/越界由电机库拒绝。 */
static int WritePitchKp(uint32_t bits, DjiMotorPidLoop_e loop)
{
    float value;
    memcpy(&value, &bits, sizeof(value));
    return GimbalControl_SetPitchKp(loop, value);
}
/* 可调变量目录的速度环Kp写入入口。 */
static int WritePitchSpeedKp(uint32_t bits) { return WritePitchKp(bits, DJI_MOTOR_SPEED_PID); }
/* 可调变量目录的位置环Kp写入入口。 */
static int WritePitchPositionKp(uint32_t bits) { return WritePitchKp(bits, DJI_MOTOR_POSITION_PID); }

/* 一次只改APP惯性环的一项增益，完整候选交给GimbalControl校验。 */
static int WriteGimbalPid(uint32_t bits,
                       GimbalPidLoop_e loop, GimbalPidParameter_e field)
{
    float value;
    memcpy(&value, &bits, sizeof(value));
    return GimbalControl_SetYawPidParameter(loop, field, value);
}
/* 六个目录写入口，明确区分速度内环与位置外环。 */
static int WriteYawSpeedKp(uint32_t bits) { return WriteGimbalPid(bits, GIMBAL_SPEED_PID, GIMBAL_PID_KP); }
/* 将速度内环Ki写入请求交给云台所有者校验。 */
static int WriteYawSpeedKi(uint32_t bits) { return WriteGimbalPid(bits, GIMBAL_SPEED_PID, GIMBAL_PID_KI); }
/* 将速度内环Kd写入请求交给云台所有者校验。 */
static int WriteYawSpeedKd(uint32_t bits) { return WriteGimbalPid(bits, GIMBAL_SPEED_PID, GIMBAL_PID_KD); }
/* 将位置外环Kp写入请求交给云台所有者校验。 */
static int WriteYawPositionKp(uint32_t bits) { return WriteGimbalPid(bits, GIMBAL_POSITION_PID, GIMBAL_PID_KP); }
/* 将位置外环Ki写入请求交给云台所有者校验。 */
static int WriteYawPositionKi(uint32_t bits) { return WriteGimbalPid(bits, GIMBAL_POSITION_PID, GIMBAL_PID_KI); }
/* 将位置外环Kd写入请求交给云台所有者校验。 */
static int WriteYawPositionKd(uint32_t bits) { return WriteGimbalPid(bits, GIMBAL_POSITION_PID, GIMBAL_PID_KD); }

/* 底盘追随Kp交给云台应用所有者，不修改电机PID。 */
static int WriteFollowKp(uint32_t bits)
{
    float value;
    memcpy(&value, &bits, sizeof(value));
    return GimbalControl_SetFollowKp(value);
}

/* 底盘追随D经应用所有者校验，不改电机内外环。 */
static int WriteFollowKd(uint32_t bits)
{
    float value;
    memcpy(&value, &bits, sizeof(value));
    return GimbalControl_SetFollowKd(value);
}

/* 元数据仅在Init填充；HostDebug持有只读视图，不拥有电机参数。 */
static HostDebugExport_t s_exports[IDX_COUNT] =
{
    {{0x0231u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.gyro_sensor_x", "rad/s"}, 0},
    {{0x0232u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.gyro_sensor_y", "rad/s"}, 0},
    {{0x0233u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.gyro_sensor_z", "rad/s"}, 0},
    {{0x0731u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "yaw.position", "deg"}, 0},
    {{0x0711u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "yaw.velocity", "rad/s"}, 0},
    {{0x0701u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "yaw.target_velocity", "rad/s"}, 0},
    {{0x0732u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "yaw.target_position", "deg"}, 0},
    {{0x0A05u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "pitch.position", "deg"}, 0},
    {{0x0A03u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "pitch.velocity", "rad/s"}, 0},
    {{0x0A06u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "pitch.target_velocity", "rad/s"}, 0},
    {{0x0A07u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "pitch.target_position", "deg"}, 0},
    {{0x0A10u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "pitch.speed_kp", "s/rad"}, WritePitchSpeedKp},
    {{0x0A11u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "pitch.position_kp", "1/s"}, WritePitchPositionKp},
    {{0x0241u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.accel_sensor_x", "m/s2"}, 0},
    {{0x0242u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.accel_sensor_y", "m/s2"}, 0},
    {{0x0243u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.accel_sensor_z", "m/s2"}, 0},
    {{0x0263u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.yaw", "deg"}, 0},
    {{0x0740u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "yaw.imu_speed_kp", "s/rad"}, WriteYawSpeedKp},
    {{0x0741u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "yaw.imu_speed_ki", "1/rad"}, WriteYawSpeedKi},
    {{0x0742u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "yaw.imu_speed_kd", "s2/rad"}, WriteYawSpeedKd},
    {{0x0743u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "yaw.imu_position_kp", "1/s"}, WriteYawPositionKp},
    {{0x0744u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "yaw.imu_position_ki", "1/s2"}, WriteYawPositionKi},
    {{0x0745u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "yaw.imu_position_kd", "1"}, WriteYawPositionKd},
    {{0x0D01u, PROTO_DEBUG_I32, 0u, 0u, 0u, 0u, "link.vx_mm_s", "mm/s"}, 0},
    {{0x0D02u, PROTO_DEBUG_I32, 0u, 0u, 0u, 0u, "link.vy_mm_s", "mm/s"}, 0},
    {{0x0D03u, PROTO_DEBUG_I32, 0u, 0u, 0u, 0u, "link.wz_mrad_s", "mrad/s"}, 0},
    {{0x0D04u, PROTO_DEBUG_U32, 0u, 0u, 0u, 0u, "link.flags", ""}, 0},
    {{0x0D05u, PROTO_DEBUG_U32, 0u, 0u, 0u, 0u, "link.tx_frames", "count"}, 0},
    {{0x0D06u, PROTO_DEBUG_U32, 0u, 0u, 0u, 0u, "link.tx_rejected", "count"}, 0},
    {{0x0D07u, PROTO_DEBUG_I32, 0u, 0u, 0u, 0u, "link.joint_mrad", "mrad"}, 0},
    {{0x0D08u, PROTO_DEBUG_U32, 0u, 0u, 0u, 0u, "link.mode", ""}, 0},
    {{0x0D10u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "follow.kp", "1/s"}, WriteFollowKp},
    {{0x0D12u, PROTO_DEBUG_F32, PROTO_DEBUG_READ_WRITE, 0u, 0u, 0u, "follow.kd", "1"}, WriteFollowKd},
};

/* 编码有限浮点观测；无效样本不冒充有效的零值。 */
static void CaptureFloat(uint32_t *bits, uint64_t *valid, uint8_t index, float value)
{
    bits[index] = ProtoDebug_FloatBits(value);
    if ((bits[index] & 0x7F800000u) != 0x7F800000u)
        *valid |= (uint64_t)1u << index;
}

/* 整数/计数观测按原始位模式导出，不做浮点近似。 */
static void CaptureInteger(uint32_t *bits, uint64_t *valid, uint8_t index, uint32_t value)
{
    bits[index] = value;
    *valid |= (uint64_t)1u << index;
}

/* 仅从所有者取副本；不更新反馈、不计算PID、不修改任何运动目标。 */
static uint64_t HostDebugExports_Capture(uint32_t now_us, uint32_t *bits)
{
    ImuOutput_t imu;
    DjiMotorStateData_t state;
    DjiMotorControlData_t control;
    DjiMotorOutputData_t output;
    GimbalControlStatus_t yaw;
    GimbalYawControl_t gimbal_control;
    uint64_t valid = 0u;
    uint8_t i;
    (void)now_us;
    memset(bits, 0, sizeof(uint32_t) * IDX_COUNT);
    GimbalControl_GetStatus(&yaw);

    if (Bmi088_GetOutput(&imu) && (uint32_t)(SystemTimebase_NowUs() - imu.timestamp_us) < 10000u)
    {
        for (i = 0u; i < 3u; ++i)
        {
            CaptureFloat(bits, &valid, (uint8_t)(IDX_GYRO_X + i), imu.gyro_sensor_rad_s[i]);
            CaptureFloat(bits, &valid, (uint8_t)(IDX_ACCEL_X + i), imu.accel_sensor_mps2[i]);
        }
        if (imu.attitude_flags & 1u) /* ImuOutput: bit0为姿态有效。 */
            CaptureFloat(bits, &valid, IDX_IMU_YAW, imu.euler_rad[2] * RAD_TO_DEG);
    }

    if (GimbalControl_GetYawState(&state) &&
        (uint32_t)(SystemTimebase_NowUs() - state.rx_timestamp_us) < DJI_MOTOR_FEEDBACK_TIMEOUT_US)
    {
        CaptureFloat(bits, &valid, IDX_YAW_POSITION, state.motor_single_turn_rad * RAD_TO_DEG);
        CaptureFloat(bits, &valid, IDX_YAW_SPEED, state.motor_speed_rad_s);
    }
    if (GimbalControl_GetYawControl(&gimbal_control))
    {
        if (yaw.mode != GIMBAL_CONTROL_STOP)
            CaptureFloat(bits, &valid, IDX_YAW_TARGET_POSITION, gimbal_control.heading_target_rad * RAD_TO_DEG);
        CaptureFloat(bits, &valid, IDX_YAW_IMU_SPEED_KP, gimbal_control.speed_pid.kp);
        CaptureFloat(bits, &valid, IDX_YAW_IMU_SPEED_KI, gimbal_control.speed_pid.ki);
        CaptureFloat(bits, &valid, IDX_YAW_IMU_SPEED_KD, gimbal_control.speed_pid.kd);
        CaptureFloat(bits, &valid, IDX_YAW_IMU_POSITION_KP, gimbal_control.position_pid.kp);
        CaptureFloat(bits, &valid, IDX_YAW_IMU_POSITION_KI, gimbal_control.position_pid.ki);
        CaptureFloat(bits, &valid, IDX_YAW_IMU_POSITION_KD, gimbal_control.position_pid.kd);
        CaptureFloat(bits, &valid, IDX_YAW_TARGET_SPEED, gimbal_control.speed_reference_rad_s);
    }
    if (GimbalControl_GetPitchState(&state) &&
        (uint32_t)(SystemTimebase_NowUs() - state.rx_timestamp_us) < DJI_MOTOR_FEEDBACK_TIMEOUT_US)
    {
        CaptureFloat(bits, &valid, IDX_PITCH_POSITION, state.motor_single_turn_rad * RAD_TO_DEG);
        CaptureFloat(bits, &valid, IDX_PITCH_SPEED, state.motor_speed_rad_s);
    }
    if (GimbalControl_GetPitchControl(&control))
    {
        CaptureFloat(bits, &valid, IDX_PITCH_TARGET_POSITION, control.target_position_rad * RAD_TO_DEG);
        CaptureFloat(bits, &valid, IDX_PITCH_SPEED_KP, control.speed_pid.kp);
        CaptureFloat(bits, &valid, IDX_PITCH_POSITION_KP, control.position_pid.kp);
    }
    if (GimbalControl_GetPitchOutput(&output))
        CaptureFloat(bits, &valid, IDX_PITCH_TARGET_SPEED, output.speed_reference_rad_s);
    {
        RobotLinkDiag_t link;
        RobotLink_GetDiag(&link);
        CaptureInteger(bits, &valid, IDX_LINK_VX, (uint32_t)(int32_t)link.vx_mm_s);
        CaptureInteger(bits, &valid, IDX_LINK_VY, (uint32_t)(int32_t)link.vy_mm_s);
        CaptureInteger(bits, &valid, IDX_LINK_WZ, (uint32_t)(int32_t)link.wz_mrad_s);
        CaptureInteger(bits, &valid, IDX_LINK_JOINT, (uint32_t)(int32_t)link.joint_mrad);
        CaptureInteger(bits, &valid, IDX_LINK_FLAGS, (uint32_t)link.flags);
        CaptureInteger(bits, &valid, IDX_LINK_TX, link.submissions);
        CaptureInteger(bits, &valid, IDX_LINK_REJECTED, link.rejected);
        CaptureInteger(bits, &valid, IDX_LINK_MODE, link.mode);
    }
    CaptureFloat(bits, &valid, IDX_FOLLOW_KP, GimbalControl_GetFollowKp());
    CaptureFloat(bits, &valid, IDX_FOLLOW_KD, GimbalControl_GetFollowKd());
    return valid;
}

/* 同源填入一个增益的默认值及范围，不维护另一份活动参数。 */
static void SetGainMetadata(uint8_t index, float default_value, float maximum)
{
    s_exports[index].descriptor.default_bits = ProtoDebug_FloatBits(default_value);
    s_exports[index].descriptor.min_bits = ProtoDebug_FloatBits(0.0f);
    s_exports[index].descriptor.max_bits = ProtoDebug_FloatBits(maximum);
}

/* Pitch范围由电机库、Yaw惯性范围由APP提供，目录ID和物理含义不变。 */
int HostDebugExports_Init(void)
{
    SetGainMetadata(IDX_PITCH_SPEED_KP, PITCH_MOTOR_CONFIG.speed_pid.kp, DJI_MOTOR_SPEED_KP_MAX);
    SetGainMetadata(IDX_PITCH_POSITION_KP, PITCH_MOTOR_CONFIG.position_pid.kp, DJI_MOTOR_POSITION_KP_MAX);
    SetGainMetadata(IDX_YAW_IMU_SPEED_KP, YAW_SPEED_PID_CONFIG.kp, GIMBAL_SPEED_KP_MAX);
    SetGainMetadata(IDX_YAW_IMU_SPEED_KI, YAW_SPEED_PID_CONFIG.ki, GIMBAL_SPEED_KI_MAX);
    SetGainMetadata(IDX_YAW_IMU_SPEED_KD, YAW_SPEED_PID_CONFIG.kd, GIMBAL_SPEED_KD_MAX);
    SetGainMetadata(IDX_YAW_IMU_POSITION_KP, YAW_POSITION_PID_CONFIG.kp, GIMBAL_POSITION_KP_MAX);
    SetGainMetadata(IDX_YAW_IMU_POSITION_KI, YAW_POSITION_PID_CONFIG.ki, GIMBAL_POSITION_KI_MAX);
    SetGainMetadata(IDX_YAW_IMU_POSITION_KD, YAW_POSITION_PID_CONFIG.kd, GIMBAL_POSITION_KD_MAX);
    SetGainMetadata(IDX_FOLLOW_KP, YAW_FOLLOW_KP_DEFAULT, YAW_FOLLOW_KP_MAX);
    SetGainMetadata(IDX_FOLLOW_KD, YAW_FOLLOW_KD_DEFAULT, YAW_FOLLOW_KD_MAX);
    return HostDebug_Init(s_exports, IDX_COUNT, HostDebugExports_Capture);
}
