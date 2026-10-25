#include "host_link.h"

#include <string.h>

#include "app_boot.h"
#include "attitude_messages.h"
#include "attitude_service.h"
#include "bb_esc.h"
#include "bb_system.h"
#include "can_service.h"
#include "mpu6600.h"
#include "config_service.h"
#include "control_tick.h"
#include "esc_messages.h"
#include "esc_service.h"
#include "frame.h"
#include "imu_messages.h"
#include "imu_service.h"
#include "motor_messages.h"
#include "motor_service.h"
#include "protocol_ids.h"
#include "status_messages.h"
#include "system_messages.h"
#include "timebase.h"
#include "uart_rx_port.h"
#include "uart_tx_service.h"

#include "FreeRTOS.h"
#include "task.h"

/* 接收任务优先级 5：高于 CAN 解析(4) 与 SystemService(2)，低于控制任务(6)。
 * 依据是截止时间——循环 DMA 缓冲 512B，115200 下 44ms、921600 下 5.6ms 就会被写穿，而 CAN 侧的
 * 最新值槽本来就允许被覆盖。ADR-005 要求新任务在第一次实现时按截止时间测定。 */
#define HOST_LINK_TASK_STACK_WORDS   512u
#define HOST_LINK_TASK_PRIORITY      (tskIDLE_PRIORITY + 5u)

#define HOST_LINK_DRAIN_CHUNK        64u
#define HOST_LINK_ROUND_BUDGET_BYTES 512u

/* 残帧超时是 RAM 参数（PROTO_PARAM_HOST_FRAME_TIMEOUT_MS，默认 2000ms，
 * 与 Bootloader 的 PROTO_BL_FRAME_TIMEOUT_MS 同量级）。每个轮次开头重新取值：
 * 修改在下一个边界生效，不会在解析一帧的中途换阈值。0 表示还没取到，此时不做超时判断。 */

static StaticTask_t s_task_control;
static StackType_t  s_task_stack[HOST_LINK_TASK_STACK_WORDS];
static TaskHandle_t s_task;

static FrameParser_t s_parser;
static ProtoFrame_t  s_frame;
static uint32_t      s_parser_progress_ms;
static uint32_t      s_frame_timeout_ms;

static volatile HostLinkDiag_t s_diag;

static void HostLink_Send(uint8_t msg_id, uint8_t status, uint16_t seq, uint32_t value,
                          const uint8_t *payload, uint16_t length)
{
    (void)UartTxService_SubmitTransaction(msg_id, status, seq, 0u, value, payload, length);
}

static void HostLink_SendStatus(uint8_t req_msg_id, uint16_t seq, uint8_t status)
{
    HostLink_Send(PROTO_RESPONSE_ID(req_msg_id), status, seq, 0u, 0, 0u);
}

static void HostLink_HandlePing(const ProtoFrame_t *frame)
{
    uint8_t info[PROTO_SYSTEM_CAPABILITY_BYTES];
    uint16_t info_length;
    ProtoSystemCapability_t capability;

    capability.protocol_version = PROTO_VERSION;
    capability.ota_block_bytes  = PROTO_OTA_BLOCK_BYTES;
    info_length = ProtoSystem_EncodeCapability(info, (uint16_t)sizeof(info),
                                                &capability);
    HostLink_Send(PROTO_RESPONSE_ID(PROTO_MSG_PING), PROTO_STATUS_OK, frame->seq, 0u,
                  info, info_length);
}

static void HostLink_HandleEnterUpgrade(const ProtoFrame_t *frame)
{
    /* 升级应答必须确认已发完才能复位，否则上位机收不到、只会看到超时。
     * 发送所有权在 uart_tx_service，所以这里是"提交并等发完"，不是直接写串口。
     * 等待超时也照样复位：复位是主机请求的语义，应答丢失由主机重发覆盖。 */
    (void)UartTxService_SubmitAndFlush(PROTO_RESPONSE_ID(frame->msg_id), PROTO_STATUS_OK,
                                       frame->seq, 0u, 0u, 0, 0u,
                                       PROTO_HOST_TIMEOUT_MS);

    /* "复位前先置安全态"这一顺序由 AppBoot_RequestUpgrade() 统一定义。 */
    AppBoot_RequestUpgrade();   /* 不返回 */
}

/* 状态快照是聚合视图：只读各模块既有的只读出口与 SystemLifecycleBB。
 * 它不写任何控制量，也不改变任何模块状态（ADR-012：诊断只观察）。 */
static void HostLink_HandleStatusQuery(const ProtoFrame_t *frame)
{
    ProtoStatusSnapshot_t     status;
    uint8_t                   payload[PROTO_STATUS_SNAPSHOT_BYTES];
    uint16_t                  length;
    HostLinkDiag_t            link;
    ControlTickDiag_t         tick;
    CanServiceDiag_t          can;
    SystemLifecycleSnapshot_t lifecycle;

    HostLink_GetDiagnostics(&link);
    ControlTick_GetDiagnostics(&tick);
    CanService_GetDiagnostics(&can);

    (void)memset(&status, 0, sizeof(status));
    status.uptime_ms = Timebase_NowMs();
    if (SystemLifecycleBB_ReadLatest(&lifecycle))
    {
        status.phase                  = (uint8_t)lifecycle.data.phase;
        status.control_output_allowed = lifecycle.data.control_output_allowed;
        status.lifecycle_valid        = 1u;
    }

    status.tick_periods_run            = tick.periods_run;
    status.tick_missed_periods         = tick.missed_periods;
    status.tick_max_exec_us            = tick.max_exec_us;
    status.tick_max_release_latency_us = tick.max_release_latency_us;

    status.rx_bytes        = link.rx_bytes;
    status.rx_lost_bytes   = link.rx_lost_bytes;
    status.frames_ok       = link.frames_ok;
    status.crc_errors      = link.crc_errors;
    status.length_errors   = link.length_errors;
    status.frame_timeouts  = link.frame_timeouts;
    status.unknown_msg_id  = link.unknown_msg_id;
    status.tx_sent         = link.tx_sent;
    status.tx_dropped      = link.tx_dropped;

    status.can2_rx_frames  = can.rx_isr_frames;
    status.can2_tx_sent    = can.tx_sent;
    status.can2_rx_overrun = can.rx_fifo_overrun;

    status.stack_free_count = (uint8_t)PROTO_TASK_SLOT_COUNT;
    status.stack_free_words[PROTO_TASK_SLOT_CAN2_PARSER] = (uint16_t)can.stack_free_words_parser;
    status.stack_free_words[PROTO_TASK_SLOT_CAN_TX]      = (uint16_t)can.stack_free_words_tx;
    status.stack_free_words[PROTO_TASK_SLOT_UART_RX]     = (uint16_t)link.task_stack_free_words;
    status.stack_free_words[PROTO_TASK_SLOT_UART_TX]     = (uint16_t)link.tx_task_stack_free_words;

    length = ProtoStatus_EncodeSnapshot(payload, (uint16_t)sizeof(payload), &status);
    if (length != 0u)
    {
        HostLink_Send(PROTO_RESPONSE_ID(PROTO_MSG_STATUS_QUERY), PROTO_STATUS_OK,
                      frame->seq, 0u, payload, length);
    }
}

/* 三个调参消息共用同一形状的快照响应，所以只有一套编码与发送。
 * value 用于携带"第一个非法槽位 + 1"（0 表示整体不符），不成功时也回当前值，
 * 让上位机立刻看到实际生效的是什么。 */
static void HostLink_SendConfigSnapshot(uint8_t req_msg_id, uint16_t seq, uint8_t status,
                                        uint32_t value,
                                        const ProtoConfigSnapshot_t *snapshot)
{
    uint8_t  payload[PROTO_CONFIG_SNAPSHOT_BYTES];
    uint16_t length;

    length = ProtoConfig_EncodeSnapshot(payload, (uint16_t)sizeof(payload), snapshot);
    if (length != 0u)
    {
        HostLink_Send(PROTO_RESPONSE_ID(req_msg_id), status, seq, value, payload, length);
    }
}

static void HostLink_SendActiveSnapshot(uint8_t req_msg_id, uint16_t seq, uint8_t status,
                                        uint32_t value)
{
    ProtoConfigSnapshot_t snapshot;
    ConfigSnapshot_t      topic;
    uint8_t               index;

    (void)memset(&snapshot, 0, sizeof(snapshot));
    snapshot.which = PROTO_CONFIG_WHICH_ACTIVE;
    snapshot.count = (uint8_t)PROTO_PARAM_COUNT;

    if (ConfigBB_ReadLatest(&topic))
    {
        snapshot.revision = topic.data.revision;
        snapshot.dirty    = topic.data.dirty;
        for (index = 0u; index < (uint8_t)PROTO_PARAM_COUNT; ++index)
        {
            snapshot.values[index] = topic.data.values[index];
        }
    }
    else
    {
        /* 主题未就绪不是"参数为 0"：用 ERR_STATE 让上位机区分"读不到"和"读到 0"。 */
        status = PROTO_STATUS_ERR_STATE;
    }

    HostLink_SendConfigSnapshot(req_msg_id, seq, status, value, &snapshot);
}

static void HostLink_HandleConfigRead(const ProtoFrame_t *frame)
{
    ProtoConfigSnapshot_t snapshot;
    ConfigData_t          defaults;
    uint8_t               index;

    if (frame->length != PROTO_CONFIG_READ_BYTES)
    {
        HostLink_SendActiveSnapshot(frame->msg_id, frame->seq, PROTO_STATUS_ERR_LENGTH, 0u);
        return;
    }

    if (frame->payload[0] == PROTO_CONFIG_WHICH_DEFAULTS)
    {
        ConfigService_ReadDefaults(&defaults);
        (void)memset(&snapshot, 0, sizeof(snapshot));
        snapshot.revision = 0u;   /* 源码默认值不参与版本计数 */
        snapshot.dirty    = 0u;
        snapshot.which    = PROTO_CONFIG_WHICH_DEFAULTS;
        snapshot.count    = (uint8_t)PROTO_PARAM_COUNT;
        for (index = 0u; index < (uint8_t)PROTO_PARAM_COUNT; ++index)
        {
            snapshot.values[index] = defaults.values[index];
        }
        HostLink_SendConfigSnapshot(frame->msg_id, frame->seq, PROTO_STATUS_OK, 0u, &snapshot);
        return;
    }

    if (frame->payload[0] != PROTO_CONFIG_WHICH_ACTIVE)
    {
        HostLink_SendActiveSnapshot(frame->msg_id, frame->seq, PROTO_STATUS_ERR_PARAM, 0u);
        return;
    }

    HostLink_SendActiveSnapshot(frame->msg_id, frame->seq, PROTO_STATUS_OK, 0u);
}

static void HostLink_HandleConfigWrite(const ProtoFrame_t *frame)
{
    ProtoConfigWrite_t request;
    uint8_t            rejected = 0u;

    if (ProtoConfig_DecodeWriteRequest(frame->payload, frame->length, &request) == 0)
    {
        HostLink_SendActiveSnapshot(frame->msg_id, frame->seq, PROTO_STATUS_ERR_LENGTH, 0u);
        return;
    }

    if (ConfigService_Apply(request.values, request.count, &rejected) == 0)
    {
        HostLink_SendActiveSnapshot(frame->msg_id, frame->seq, PROTO_STATUS_ERR_PARAM,
                                    (uint32_t)rejected);
        return;
    }

    HostLink_SendActiveSnapshot(frame->msg_id, frame->seq, PROTO_STATUS_OK, 0u);
}

static void HostLink_HandleConfigReset(const ProtoFrame_t *frame)
{
    if (frame->length != 0u)
    {
        HostLink_SendActiveSnapshot(frame->msg_id, frame->seq, PROTO_STATUS_ERR_LENGTH, 0u);
        return;
    }

    ConfigService_Reset();
    HostLink_SendActiveSnapshot(frame->msg_id, frame->seq, PROTO_STATUS_OK, 0u);
}

/* 陀螺读回：op=0 只读，op=1 先请求重新标定再回当前状态。
 * 它只读 ImuSampleBB 与 Imu Service 的诊断出口，不碰 SPI、不决定采样时机。 */
static void HostLink_HandleImuQuery(const ProtoFrame_t *frame)
{
    ProtoImuSnapshot_t snapshot;
    ImuSampleSnapshot_t   topic;
    ImuServiceDiag_t    diag;
    Mpu6600Diag_t       device;
    Mpu6600Diag_t       accel_device;
    uint8_t             payload[PROTO_IMU_SNAPSHOT_BYTES];
    uint8_t             op = PROTO_IMU_OP_READ;
    uint8_t             status = PROTO_STATUS_OK;
    uint16_t            length;

    if (ProtoImu_DecodeRequest(frame->payload, frame->length, &op) == 0)
    {
        HostLink_SendStatus(frame->msg_id, frame->seq, PROTO_STATUS_ERR_LENGTH);
        return;
    }
    if (op == PROTO_IMU_OP_CALIBRATE)
    {
        ImuService_RequestCalibration();   /* 设备必须静止；上位机负责提示 */
    }

    /* op=2：只要资源证据（栈水位 + 单次采样耗时），不读样本主题。
     * 这里自己再取一次诊断：op=0 的那次下面的路径照旧，两条路互不影响。 */
    if (op == PROTO_IMU_OP_MONITOR)
    {
        ProtoImuMonitor_t monitor;
        uint16_t           monitor_length;

        ImuService_GetDiagnostics(&diag);
        (void)memset(&monitor, 0, sizeof(monitor));
        monitor.imu_task_stack_free_words = (uint16_t)ImuService_GetStackFreeWords();
        monitor.gyro_exec_us_max          = (uint16_t)diag.gyro_exec_us_max;
        monitor.accel_exec_us_max         = (uint16_t)diag.accel_exec_us_max;
        monitor.exec_sample_count         = diag.exec_sample_count;
        monitor.gyro_exec_us_p50          = diag.gyro_exec_us_p50;
        monitor.gyro_exec_us_p95          = diag.gyro_exec_us_p95;
        monitor.accel_exec_us_p50         = diag.accel_exec_us_p50;
        monitor.accel_exec_us_p95         = diag.accel_exec_us_p95;

        monitor_length = ProtoImu_EncodeMonitor(payload, (uint16_t)sizeof(payload), &monitor);
        if (monitor_length != 0u)
        {
            HostLink_Send(PROTO_RESPONSE_ID(frame->msg_id), PROTO_STATUS_OK, frame->seq, 0u,
                          payload, monitor_length);
        }
        return;
    }

    ImuService_GetDiagnostics(&diag);
    Mpu6600_GetDiagnostics(&device);
    /* A 板一颗 MPU6600 同时供陀螺和加计：两个器件诊断字段同值。线格式（108B 快照里
     * 的 last_chip_id / accel_last_chip_id）保持不变，两个字段都会给出同一个 WHO_AM_I。 */
    accel_device = device;

    (void)memset(&snapshot, 0, sizeof(snapshot));
    snapshot.calibrated         = diag.calibrated;
    snapshot.chip_ok            = diag.chip_ok;
    snapshot.last_chip_id       = device.last_chip_id;
    snapshot.calibration_state  = diag.calibration_state;
    snapshot.drdy_isr_count     = diag.drdy_isr_count;
    snapshot.sample_count       = diag.sample_count;
    snapshot.read_failures      = diag.read_failures;
    snapshot.missed_count       = diag.missed_count;
    snapshot.notifications      = diag.notifications;

    snapshot.accel_chip_ok             = diag.accel_chip_ok;
    snapshot.accel_last_chip_id        = accel_device.last_chip_id;
    snapshot.acc_drdy_isr_count        = diag.acc_drdy_isr_count;
    snapshot.acc_sample_count          = diag.acc_sample_count;
    snapshot.acc_missed_count          = diag.acc_missed_count;
    snapshot.acc_read_failures         = diag.acc_read_failures;
    snapshot.temperature_samples       = diag.temperature_samples;
    snapshot.temperature_read_failures = diag.temperature_read_failures;

    if (ImuSampleBB_ReadLatest(&topic))
    {
        snapshot.gyro_rad_s[0]      = topic.data.gyro_rad_s[0];
        snapshot.gyro_rad_s[1]      = topic.data.gyro_rad_s[1];
        snapshot.gyro_rad_s[2]      = topic.data.gyro_rad_s[2];
        snapshot.gyro_bias_rad_s[0] = topic.data.gyro_bias_rad_s[0];
        snapshot.gyro_bias_rad_s[1] = topic.data.gyro_bias_rad_s[1];
        snapshot.gyro_bias_rad_s[2] = topic.data.gyro_bias_rad_s[2];
        snapshot.sample_timestamp_us = topic.data.sample_timestamp_us;
        snapshot.sample_interval_us  = topic.data.sample_interval_us;

        snapshot.acc_mps2[0]         = topic.data.acc_mps2[0];
        snapshot.acc_mps2[1]         = topic.data.acc_mps2[1];
        snapshot.acc_mps2[2]         = topic.data.acc_mps2[2];
        snapshot.acc_timestamp_us    = topic.data.acc_timestamp_us;
        snapshot.acc_interval_us     = topic.data.acc_interval_us;
        snapshot.temperature_c       = topic.data.temperature_c;
        snapshot.acc_valid           = topic.data.acc_valid;
        snapshot.temperature_valid   = topic.data.temperature_valid;
    }
    else
    {
        status = PROTO_STATUS_ERR_STATE;   /* 主题还没发布过：区分"读不到"和"读到 0" */
    }

    length = ProtoImu_EncodeSnapshot(payload, (uint16_t)sizeof(payload), &snapshot);
    if (length != 0u)
    {
        HostLink_Send(PROTO_RESPONSE_ID(frame->msg_id), status, frame->seq, 0u, payload, length);
    }
}

/* 姿态读回（0x45）：op=0 读快照，op=2 跑估计器自检。
 * 它只读 AttitudeBB 与 Attitude Service 的诊断出口，不碰算法、不做角度换算。
 * 注意 op=2 会在调用者的任务上下文里跑完七项自检（含两万步积分），
 * 期间本链路被阻塞数毫秒——这是台架命令，不是常态。 */
static void HostLink_HandleAttitudeQuery(const ProtoFrame_t *frame)
{
    ProtoAttitudeSnapshot_t snapshot;
    AttitudeSnapshot_t      topic;
    AttitudeServiceDiag_t   diag;
    uint8_t                 payload[PROTO_ATTITUDE_SNAPSHOT_BYTES];
    uint8_t                 op = PROTO_ATTITUDE_OP_READ;
    uint8_t                 status = PROTO_STATUS_OK;
    uint16_t                length;

    if (ProtoAttitude_DecodeRequest(frame->payload, frame->length, &op) == 0)
    {
        HostLink_SendStatus(frame->msg_id, frame->seq, PROTO_STATUS_ERR_LENGTH);
        return;
    }

    if (op == PROTO_ATTITUDE_OP_SELFTEST)
    {
        ProtoAttitudeSelfTest_t result;

        (void)memset(&result, 0, sizeof(result));
        result.check_mask = AttitudeService_RunEstimatorSelfTest(result.quat_a, result.quat_b);
        AttitudeService_GetDiagnostics(&diag);   /* 自检会刷新 resets 与 aligned */
        result.hard_resets = diag.resets;
        result.updates     = diag.updates;

        length = ProtoAttitude_EncodeSelfTest(payload, (uint16_t)sizeof(payload), &result);
        if (length != 0u)
        {
            HostLink_Send(PROTO_RESPONSE_ID(frame->msg_id), PROTO_STATUS_OK, frame->seq, 0u,
                          payload, length);
        }
        return;
    }

    AttitudeService_GetDiagnostics(&diag);

    (void)memset(&snapshot, 0, sizeof(snapshot));
    snapshot.estimator   = diag.estimator_id;
    snapshot.aligned     = diag.aligned;
    snapshot.hard_resets = diag.resets;
    snapshot.updates     = diag.updates;
    snapshot.coalesced   = diag.coalesced;

    if (AttitudeBB_ReadLatest(&topic))
    {
        snapshot.quat_wxyz[0] = topic.data.quat_wxyz[0];
        snapshot.quat_wxyz[1] = topic.data.quat_wxyz[1];
        snapshot.quat_wxyz[2] = topic.data.quat_wxyz[2];
        snapshot.quat_wxyz[3] = topic.data.quat_wxyz[3];
        snapshot.euler_rad[0] = topic.data.euler_rad[0];
        snapshot.euler_rad[1] = topic.data.euler_rad[1];
        snapshot.euler_rad[2] = topic.data.euler_rad[2];
        snapshot.sample_ts_us = topic.data.sample_ts_us;
        snapshot.flags        = topic.data.flags;
        snapshot.age_us = (snapshot.sample_ts_us != 0u)
            ? Timebase_ElapsedUs(snapshot.sample_ts_us, Timebase_NowUs())
            : 0u;
    }
    else
    {
        status = PROTO_STATUS_ERR_STATE;   /* 主题还没发布过：区分"读不到"和"读到 0" */
    }

    length = ProtoAttitude_EncodeSnapshot(payload, (uint16_t)sizeof(payload), &snapshot);
    if (length != 0u)
    {
        HostLink_Send(PROTO_RESPONSE_ID(frame->msg_id), status, frame->seq, 0u, payload, length);
    }
}

/* 电机台架入口（0x50）：
 *   op=0 只读（反馈 + CAN1 诊断 + 台架状态）
 *   op=1 设定电流——**这一帧同时就是授权**，只给 500ms 窗口（见 motor_service.h）
 *   op=2 立即 STOP
 * 本函数不自己判断"能不能输出"：那是 SystemService_OutputAllowed() 的唯一职责，
 * 电机服务在发送前的每一个 1ms tick 里都会再问一次。 */
static void HostLink_HandleMotorBench(const ProtoFrame_t *frame)
{
    ProtoMotorBenchSnapshot_t snapshot;
    MotorServiceFeedback_t    feedback;
    MotorServiceBenchDiag_t   bench;
    CanServiceBusDiag_t       bus;
    uint8_t                   payload[PROTO_MOTOR_SNAPSHOT_BYTES];
    uint8_t                   op = PROTO_MOTOR_OP_READ;
    uint8_t                   motor_id = 0u;
    int16_t                   current_raw = 0;
    uint16_t                  length;

    if (ProtoMotor_DecodeRequest(frame->payload, frame->length, &op, &motor_id, &current_raw) == 0)
    {
        HostLink_SendStatus(frame->msg_id, frame->seq, PROTO_STATUS_ERR_LENGTH);
        return;
    }

    if (op == PROTO_MOTOR_OP_SET_CURRENT)
    {
        (void)MotorService_BenchSetCurrent(motor_id, current_raw);
    }
    else if (op == PROTO_MOTOR_OP_SET_SPEED)
    {
        /* 这里的 value 是速度环给定（转子 rpm），不是电流。 */
        (void)MotorService_BenchSetSpeed(current_raw);
    }
    else if (op == PROTO_MOTOR_OP_SET_POSITION)
    {
        /* 这里的 value 是位置环给定（转子多圈计数）。 */
        (void)MotorService_BenchSetPosition(current_raw);
    }
    else if (op == PROTO_MOTOR_OP_STOP)
    {
        MotorService_BenchStop();
    }
    else
    {
        /* op=0：纯读 */
    }

    (void)memset(&feedback, 0, sizeof(feedback));
    (void)memset(&bench, 0, sizeof(bench));
    (void)memset(&snapshot, 0, sizeof(snapshot));
    (void)MotorService_GetFeedback(motor_id, &feedback, Timebase_NowUs());
    MotorService_GetBenchDiag(&bench);
    CanService_GetBusDiag(1u, &bus);

    snapshot.motor_id        = motor_id;
    snapshot.std_id          = feedback.std_id;
    snapshot.angle_counts    = feedback.raw.angle_counts;
    snapshot.speed_rpm       = feedback.raw.speed_rpm;
    snapshot.current_raw     = feedback.raw.current_raw;
    snapshot.temperature_c   = feedback.raw.temperature_c;
    snapshot.age_ms          = (uint16_t)((feedback.age_ms > 0xFFFFu) ? 0xFFFFu : feedback.age_ms);
    snapshot.frames          = feedback.frames;
    snapshot.bench_active    = bench.active;
    snapshot.bench_flags     = bench.flags;
    snapshot.bench_current_raw = bench.current_raw;
    snapshot.bench_frames    = bench.frames_sent;

    if (feedback.online != 0u)  { snapshot.flags |= (uint8_t)PROTO_MOTOR_FLAG_ONLINE; }
    if (bus.started != 0u)      { snapshot.flags |= (uint8_t)PROTO_MOTOR_FLAG_CAN1_STARTED; }
    if (feedback.frames > 0u)   { snapshot.flags |= (uint8_t)PROTO_MOTOR_FLAG_SEEN; }

    snapshot.can1_rx_frames       = bus.rx_frames;
    snapshot.can1_rx_route_hits   = bus.rx_route_hits;
    snapshot.can1_rx_ignored      = bus.rx_ignored;
    snapshot.can1_hal_errors      = bus.hal_errors;
    snapshot.can1_rx_fifo_overrun = bus.rx_fifo_overrun;
    snapshot.can1_start_failures  = (uint8_t)((bus.start_failures > 0xFFu) ? 0xFFu : bus.start_failures);
    snapshot.can1_tec    = bus.tec;
    snapshot.can1_rec    = bus.rec;
    snapshot.can1_lec    = bus.lec;
    snapshot.can1_tx_sent = bus.tx_sent;
    snapshot.can1_last_ignored = bus.last_ignored_frame;
    snapshot.position_counts   = bench.position_counts;
    snapshot.position_setpoint = bench.position_setpoint;
    snapshot.position_glitches = bench.position_glitches;
    snapshot.loop_saturated    = bench.saturated;
    snapshot.inner_speed_setpoint = bench.setpoint_rpm;   /* 纯速度环模式下就是速度给定 */
    if (bench.speed_loop != 0u)
    {
        snapshot.loop_mode = 1u;
    }
    else if (bench.position_loop != 0u)
    {
        snapshot.loop_mode = 2u;
    }
    else
    {
        snapshot.loop_mode = 0u;
    }
    if (bus.bus_off != 0u)       { snapshot.can1_status_flags |= (uint8_t)PROTO_MOTOR_BUSFLAG_BUS_OFF; }
    if (bus.error_passive != 0u) { snapshot.can1_status_flags |= (uint8_t)PROTO_MOTOR_BUSFLAG_ERROR_PASSIVE; }
    if (bus.error_warning != 0u) { snapshot.can1_status_flags |= (uint8_t)PROTO_MOTOR_BUSFLAG_ERROR_WARNING; }

    length = ProtoMotor_EncodeSnapshot(payload, (uint16_t)sizeof(payload), &snapshot);
    if (length != 0u)
    {
        HostLink_Send(PROTO_RESPONSE_ID(frame->msg_id), PROTO_STATUS_OK, frame->seq, 0u,
                      payload, length);
    }
}

/* ---- 八路 PWM 电调：0x51 台架直发 / 0x52 读快照 ---- */

static void HostLink_SendEscSnapshot(uint8_t req_msg_id, uint16_t seq, uint8_t status)
{
    uint8_t            payload[PROTO_ESC_SNAPSHOT_BYTES];
    EscStateSnapshot_t snapshot;

    if (status != PROTO_STATUS_OK)
    {
        HostLink_SendStatus(req_msg_id, seq, status);
        return;
    }
    if (!EscStateBB_ReadLatest(&snapshot))
    {
        HostLink_SendStatus(req_msg_id, seq, PROTO_STATUS_ERR_STATE);
        return;
    }
    if (EscMessages_EncodeSnapshot(&snapshot.data, payload, (uint16_t)sizeof(payload)) == 0u)
    {
        HostLink_SendStatus(req_msg_id, seq, PROTO_STATUS_ERR_LENGTH);
        return;
    }
    HostLink_Send(PROTO_RESPONSE_ID(req_msg_id), PROTO_STATUS_OK, seq, 0u,
                  payload, PROTO_ESC_SNAPSHOT_BYTES);
}

/* 0x51：不接 CAN 也能设 8 路脉宽（上电校准/调试）；回同一份快照，方便主机确认实际生效。 */
static void HostLink_HandleEscBench(const ProtoFrame_t *frame)
{
    EscBenchCommand_t command;

    if (EscMessages_DecodeBench(frame->payload, (uint16_t)frame->length, &command) == 0)
    {
        HostLink_SendStatus(frame->msg_id, frame->seq, PROTO_STATUS_ERR_LENGTH);
        return;
    }
    EscService_BenchSetAll(&command);
    HostLink_SendEscSnapshot(frame->msg_id, frame->seq, PROTO_STATUS_OK);
}

static void HostLink_HandleEscStatus(const ProtoFrame_t *frame)
{
    if (frame->length != PROTO_ESC_STATUS_REQUEST_BYTES)
    {
        HostLink_SendStatus(frame->msg_id, frame->seq, PROTO_STATUS_ERR_LENGTH);
        return;
    }
    HostLink_SendEscSnapshot(frame->msg_id, frame->seq, PROTO_STATUS_OK);
}

static void HostLink_Dispatch(const ProtoFrame_t *frame)
{
    if (PROTO_IS_RESPONSE(frame->msg_id) != 0u)
    {
        s_diag.rx_responses += 1u;
        return;   /* 不回应响应 */
    }

    switch (frame->msg_id)
    {
        case PROTO_MSG_PING:
            HostLink_HandlePing(frame);
            break;

        case PROTO_MSG_ENTER_UPGRADE:
            HostLink_HandleEnterUpgrade(frame);
            break;

        case PROTO_MSG_STATUS_QUERY:
            HostLink_HandleStatusQuery(frame);
            break;

        case PROTO_MSG_CONFIG_READ:
            HostLink_HandleConfigRead(frame);
            break;

        case PROTO_MSG_CONFIG_WRITE:
            HostLink_HandleConfigWrite(frame);
            break;

        case PROTO_MSG_CONFIG_RESET:
            HostLink_HandleConfigReset(frame);
            break;

        case PROTO_MSG_IMU_QUERY:
            HostLink_HandleImuQuery(frame);
            break;

        case PROTO_MSG_ATTITUDE_QUERY:
            HostLink_HandleAttitudeQuery(frame);
            break;

        case PROTO_MSG_MOTOR_BENCH_QUERY:
            HostLink_HandleMotorBench(frame);
            break;

        case PROTO_MSG_ESC_BENCH:
            HostLink_HandleEscBench(frame);
            break;

        case PROTO_MSG_ESC_STATUS:
            HostLink_HandleEscStatus(frame);
            break;

        case PROTO_MSG_SESSION_START:
        case PROTO_MSG_ABORT:
        case PROTO_MSG_IMAGE_BEGIN:
        case PROTO_MSG_IMAGE_DATA:
        case PROTO_MSG_IMAGE_END:
            /* OTA 消息属于 Bootloader：APP 收到说明上位机尚未请求进入升级 */
            s_diag.err_state += 1u;
            HostLink_SendStatus(frame->msg_id, frame->seq, PROTO_STATUS_ERR_STATE);
            break;

        default:
            s_diag.unknown_msg_id += 1u;
            HostLink_SendStatus(frame->msg_id, frame->seq, PROTO_STATUS_ERR_MSG_ID);
            break;
    }
}

static void HostLink_FeedByte(uint8_t byte)
{
    int parsed = FrameParser_Push(&s_parser, byte, &s_frame);

    if (parsed > 0)
    {
        s_diag.frames_ok += 1u;
        HostLink_Dispatch(&s_frame);
        return;
    }

    if (parsed < 0)
    {
        uint8_t status;

        /* 解析器在任何错误返回时都已按收到的头部填充字段，所以这里能回消息号。 */
        if (parsed == FRAME_ERR_CRC)
        {
            s_diag.crc_errors += 1u;
            status = PROTO_STATUS_ERR_CRC16;
        }
        else
        {
            s_diag.length_errors += 1u;
            status = PROTO_STATUS_ERR_LENGTH;
        }

        if (PROTO_IS_RESPONSE(s_frame.msg_id) == 0u)
        {
            HostLink_SendStatus(s_frame.msg_id, s_frame.seq, status);
        }
    }
}

static void HostLink_RxTask(void *argument)
{
    uint8_t chunk[HOST_LINK_DRAIN_CHUNK];
    uint32_t budget;

    (void)argument;
    s_task = xTaskGetCurrentTaskHandle();
    s_parser_progress_ms = Timebase_NowMs();
    UartRxPort_Init();   /* 武装 DMA + IDLE，并把通知目标设为本任务 */

    for (;;)
    {
        /* 参数在每个轮次开头取一次（P5.3）：一个轮次内阈值不变。 */
        s_frame_timeout_ms = ConfigService_GetU32(PROTO_PARAM_HOST_FRAME_TIMEOUT_MS);
        budget = HOST_LINK_ROUND_BUDGET_BYTES;

        /* 一直取到没有新字节才睡，避免每轮只处理一帧导致缓冲写穿。 */
        for (;;)
        {
            uint32_t lost = 0u;
            uint32_t capacity = (budget < (uint32_t)HOST_LINK_DRAIN_CHUNK)
                                    ? budget : (uint32_t)HOST_LINK_DRAIN_CHUNK;
            uint32_t got = UartRxPort_Drain(chunk, capacity, &lost);
            uint32_t index;

            if (lost != 0u)
            {
                /* 有字节没能取走：残帧不可信，重新对齐后再喂新字节（与 BL 同策略）。 */
                s_diag.rx_lost_bytes += lost;
                FrameParser_Init(&s_parser);
            }
            if (got == 0u)
            {
                break;
            }

            /* 一个伪造的同步字足以让解析器一直等 payload，把后续真实帧当数据吃掉；
             * 残帧超过阈值就丢掉重新对齐。 */
            {
                uint32_t now = Timebase_NowMs();

                if ((s_frame_timeout_ms != 0u) && (s_parser.count != 0u) &&
                    ((now - s_parser_progress_ms) >= s_frame_timeout_ms))
                {
                    FrameParser_Init(&s_parser);
                    s_diag.frame_timeouts += 1u;
                }
                s_parser_progress_ms = now;
            }

            /* 先记"已取走"再解析：状态查询会在解析过程中读这份计数，如果放在循环后面，
             * 本批字节就永远看不到自己的这一次读取（实测表现是 rx_bytes 比帧数少一帧）。 */
            s_diag.rx_bytes += got;

            for (index = 0u; index < got; ++index)
            {
                HostLink_FeedByte(chunk[index]);
            }

            budget -= got;
            if (budget == 0u)
            {
                /* 一轮预算用尽且可能还有数据：让低优先级任务跑一拍再继续，
                 * 避免线路被噪声占满时把 SystemService 饿死。 */
                vTaskDelay(1);
                budget = HOST_LINK_ROUND_BUDGET_BYTES;
            }
        }

        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

int HostLink_CreateTasks(void)
{
    if (s_task != 0)
    {
        return 0;
    }
    if (UartTxService_CreateTask() == 0)
    {
        return 0;
    }

    FrameParser_Init(&s_parser);
    s_parser_progress_ms = 0u;
    (void)memset((void *)&s_diag, 0, sizeof(s_diag));

    s_task = xTaskCreateStatic(HostLink_RxTask,
                               "UartRx",
                               HOST_LINK_TASK_STACK_WORDS,
                               0,
                               HOST_LINK_TASK_PRIORITY,
                               s_task_stack,
                               &s_task_control);
    return (s_task != 0) ? 1 : 0;
}

void HostLink_GetDiagnostics(HostLinkDiag_t *out)
{
    UartRxPortDiag_t    rx;
    UartTxServiceDiag_t tx;

    if (out == 0)
    {
        return;
    }

    UartRxPort_GetDiagnostics(&rx);
    UartTxService_GetDiagnostics(&tx);

    taskENTER_CRITICAL();
    (void)memcpy(out, (const void *)&s_diag, sizeof(*out));
    taskEXIT_CRITICAL();

    out->rx_hal_errors     = rx.hal_errors;
    out->rx_start_failures = rx.start_failures;
    out->tx_submitted      = tx.submitted;
    out->tx_sent           = tx.sent;
    out->tx_dropped        = tx.dropped_full + tx.dropped_oversize;
    out->tx_task_stack_free_words = tx.task_stack_free_words;

    /* 在本任务上下文里读自己的栈水位：调用它的是状态查询处理，栈帧已经分配，
     * 所以读到的就是包含最深路径的实测值。 */
    out->task_stack_free_words = (uint32_t)uxTaskGetStackHighWaterMark(0);
}
