/* 电机测试业务：一条CAN2上四个6020和四个3508/2006可选槽。 */
#include "motor_test.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "queue.h"
#include <string.h>

/* ADD binds the selected model to one of eight fixed addresses; REMOVE releases it. */
static DjiMotorAddress_t s_motor_test_members[MOTOR_TEST_SLOTS];
static uint8_t s_motor_test_configured[MOTOR_TEST_SLOTS], s_motor_test_modes[MOTOR_TEST_SLOTS];
static uint8_t s_motor_test_models[MOTOR_TEST_SLOTS];
/* 仅暂停期间保留恢复意图；活动目标仍唯一归Device，不跟随Host连接寿命。 */
static struct
{
    uint8_t stopped, mode;
    float target;
} s_motor_test_pause[MOTOR_TEST_SLOTS];
static StaticQueue_t s_motor_test_queue_control;
MotorTestSnapshot_t g_motor_test_latest;
static QueueHandle_t s_motor_test_queue;

/* 所有目标都是转子侧；6020位置环使用单圈绝对角。 */
static DjiMotorConfig_t DefaultConfig(unsigned model)
{
    DjiMotorConfig_t config = {0};
    config.control_side = DJI_MOTOR_ROTOR_SIDE;
    config.position_feedback = model == DJI_MOTOR_GM6020 ? DJI_MOTOR_POSITION_SINGLE_TURN : DJI_MOTOR_POSITION_CONTINUOUS;
    config.direction = 1;
    config.gear_ratio = 1.0f;
    config.max_speed_rad_s = model == DJI_MOTOR_GM6020 ? 20.0f : 900.0f;
    config.max_position_rad = 6.28318530718f;
    config.position_speed_limit_rad_s = config.max_speed_rad_s;
    config.max_command_raw = model == DJI_MOTOR_M2006_C610 ? 10000 : 16384;
    if (model == DJI_MOTOR_GM6020)
    {
        config.max_command_raw = DJI_MOTOR_GM6020_VOLTAGE_MAX_RAW;
    }
    config.speed_pid.kp = model == DJI_MOTOR_GM6020 ? 0.0196608f : 0.004f;
    config.position_pid.kp = 20.0f;
    return config;
}

/* 只复制来源反馈判龄；串口连接和解析次数不决定电机在线。 */
static int IsOnline(DjiMotorAddress_t motor)
{
    DjiMotorStateData_t state;
    return DjiMotor_GetState(motor, &state) &&
        (uint32_t)(SystemTimebase_NowUs() - state.rx_timestamp_us) < DJI_MOTOR_FEEDBACK_TIMEOUT_US;
}

/* 重复停止不覆盖第一次保存的目标；实际停止始终采用速度0闭环。 */
static uint8_t Pause(unsigned slot)
{
    DjiMotorControlData_t control;
    if (!s_motor_test_pause[slot].stopped)
    {
        if (!DjiMotor_GetControl(s_motor_test_members[slot], &control)) return 4u;
        s_motor_test_pause[slot].mode = s_motor_test_modes[slot];
        s_motor_test_pause[slot].target = s_motor_test_modes[slot] == 2u ? control.target_position_rad : control.target_speed_rad_s;
    }
    if (!DjiMotor_SetPidSpeed(s_motor_test_members[slot], 0.0f, 0u)) return 4u;
    s_motor_test_modes[slot] = 1u;
    s_motor_test_pause[slot].stopped = 1u;
    return 0u;
}

/* 在线才恢复暂停前模式和目标；已启动条目不被重复恢复命令覆盖。 */
static uint8_t Resume(unsigned slot)
{
    int applied;
    if (!s_motor_test_pause[slot].stopped) return 0u;
    if (!IsOnline(s_motor_test_members[slot])) return 4u;
    applied = s_motor_test_pause[slot].mode == 2u ?
        DjiMotor_SetPidPosition(s_motor_test_members[slot], s_motor_test_pause[slot].target, 0u) :
        DjiMotor_SetPidSpeed(s_motor_test_members[slot], s_motor_test_pause[slot].target, 0u);
    if (!applied) return 4u;
    s_motor_test_modes[slot] = s_motor_test_pause[slot].mode;
    s_motor_test_pause[slot].stopped = 0u;
    return 0u;
}

/* Prepare slot addresses and the snapshot queue; motors initialize only on ADD. */
int MotorTest_Init(void)
{
    unsigned slot;
    if (s_motor_test_queue) return 0;
    for (slot = 0u; slot < MOTOR_TEST_SLOTS; ++slot)
    {
        s_motor_test_models[slot] = slot < 4u ? DJI_MOTOR_M3508_C620 : DJI_MOTOR_GM6020;
        s_motor_test_members[slot] = (DjiMotorAddress_t){1u, slot < 4u ? DJI_MOTOR_M : DJI_MOTOR_GM,
                                           (uint8_t)(slot % 4u)};
    }
    s_motor_test_queue = xQueueCreateStatic(1u, sizeof(g_motor_test_latest),
                                            (uint8_t *)&g_motor_test_latest, &s_motor_test_queue_control);
    return s_motor_test_queue != 0;
}

/* 命令只在控制拍开始应用；配置表重绑与后续计算/组提交由同一个任务顺序持有。 */
uint8_t MotorTest_Apply(const MotorTestCommand_t *command)
{
    unsigned slot;
    DjiMotorAddress_t motor;
    if (!s_motor_test_queue || !command) return 4u;
    if (command->operation == MOTOR_TEST_STOP_ALL)
    {
        for (slot = 0u; slot < MOTOR_TEST_SLOTS; ++slot)
            if (s_motor_test_configured[slot])
                if (Pause(slot)) return 4u;
        return 0u;
    }
    if (command->operation == MOTOR_TEST_RESUME_ALL)
    {
        unsigned resumed = 0u;
        for (slot = 0u; slot < MOTOR_TEST_SLOTS; ++slot)
            if (s_motor_test_configured[slot] && s_motor_test_pause[slot].stopped && IsOnline(s_motor_test_members[slot]))
            {
                if (Resume(slot)) return 4u;
                ++resumed;
            }
        return resumed ? 0u : 4u;
    }
    slot = (command->model == DJI_MOTOR_GM6020 ? 4u : 0u) + command->slot;
    motor = s_motor_test_members[slot];
    if (command->operation == MOTOR_TEST_ADD)
    {
        DjiMotorConfig_t defaults;
        if (s_motor_test_configured[slot]) return 8u;
        if ((command->mode != 1u && command->mode != 2u) ||
            (command->mode == 2u && command->model != DJI_MOTOR_GM6020)) return 5u;
        defaults = DefaultConfig(command->model);
        if (!DjiMotor_Init(motor, (DjiMotorModel_e)command->model,
                command->model == DJI_MOTOR_GM6020 ? DJI_MOTOR_DRIVE_VOLTAGE : DJI_MOTOR_DRIVE_CURRENT,
                &defaults)) return 4u;
        s_motor_test_models[slot] = command->model;
        s_motor_test_modes[slot] = command->mode;
        s_motor_test_configured[slot] = 1u;
        s_motor_test_pause[slot].stopped = 1u;
        s_motor_test_pause[slot].mode = command->mode;
        s_motor_test_pause[slot].target = 0.0f;
        return 0u;
    }
    if (!s_motor_test_configured[slot] || s_motor_test_models[slot] != command->model) return 4u;
    if (command->operation == MOTOR_TEST_STOP)
        return Pause(slot);
    if (command->operation == MOTOR_TEST_RESUME)
        return Resume(slot);
    if (command->operation == MOTOR_TEST_REMOVE)
    {
        DjiMotor_Deinit(motor);
        s_motor_test_configured[slot] = 0u;
        memset(&s_motor_test_pause[slot], 0, sizeof(s_motor_test_pause[slot]));
        return 0u;
    }
    if (!IsOnline(motor)) return 4u;
    if (command->operation == MOTOR_TEST_MODE)
    {
        DjiMotorStateData_t state;
        if (command->mode != 1u && command->mode != 2u) return 5u;
        if (command->mode == 2u && command->model != DJI_MOTOR_GM6020) return 5u;
        if (command->mode == 2u)
        {
            if (!DjiMotor_GetState(motor, &state) ||
                !DjiMotor_SetPidPosition(motor, state.motor_single_turn_rad, 0u)) return 4u;
        }
        else if (!DjiMotor_SetPidSpeed(motor, 0.0f, 0u)) return 4u;
        s_motor_test_modes[slot] = command->mode;
        s_motor_test_pause[slot].stopped = 0u;
        return 0u;
    }
    if (command->operation == MOTOR_TEST_TARGET)
    {
        if (!(s_motor_test_modes[slot] == 2u ? DjiMotor_SetPidPosition(motor, command->target, 0u) :
            DjiMotor_SetPidSpeed(motor, command->target, 0u))) return 5u;
        s_motor_test_pause[slot].stopped = 0u;
        return 0u;
    }
    if (command->operation == MOTOR_TEST_SPEED_PID)
        return DjiMotor_SetPid(motor, DJI_MOTOR_SPEED_PID, command->pid.kp, command->pid.ki, command->pid.kd) ? 0u : 5u;
    if (command->operation == MOTOR_TEST_POSITION_PID && s_motor_test_modes[slot] == 2u)
        return DjiMotor_SetPid(motor, DJI_MOTOR_POSITION_PID, command->pid.kp, command->pid.ki, command->pid.kd) ? 0u : 5u;
    return 5u;
}

/* 每拍更新实际选中的8台；未添加保持STOP，失联仍由Device原100ms规则归零。 */
void MotorTest_Step(uint32_t now_us, uint32_t dt_us, int output_enabled)
{
    MotorTestSnapshot_t snapshot = {0};
    unsigned slot;
    if (!s_motor_test_queue) return;
    snapshot.timestamp_us = now_us;
    for (slot = 0u; slot < MOTOR_TEST_SLOTS; ++slot)
    {
        DjiMotorAddress_t motor = s_motor_test_members[slot];
        DjiMotorControlData_t control;
        DjiMotorStateData_t state;
        DjiMotorOutputData_t output;
        MotorTestEntry_t *entry = &snapshot.entries[slot];
        entry->configured = s_motor_test_configured[slot];
        entry->model = s_motor_test_models[slot];
        entry->mode = s_motor_test_modes[slot];
        if (!entry->configured) continue;

        (void)DjiMotor_UpdateFeedback(motor);
        if (DjiMotor_GetControl(motor, &control))
        {
            if (!output_enabled) DjiMotor_Stop(motor);
            else if (control.mode == DJI_MOTOR_POSITION)
                (void)DjiMotor_SetPidPosition(motor, control.target_position_rad, dt_us);
            else if (control.mode == DJI_MOTOR_SPEED)
                (void)DjiMotor_SetPidSpeed(motor, control.target_speed_rad_s, dt_us);
        }
        if (DjiMotor_GetOutput(motor, &output)) entry->command_raw = output.command_after_power_limit_raw;
        if (DjiMotor_GetControl(motor, &control))
        {
            entry->target = entry->mode == 2u ? control.target_position_rad : control.target_speed_rad_s;
            entry->running = !s_motor_test_pause[slot].stopped && control.mode != DJI_MOTOR_STOP;
            entry->speed_pid = control.speed_pid;
            entry->position_pid = control.position_pid;
        }
        if (DjiMotor_GetState(motor, &state))
        {
            entry->have_feedback = 1u;
            entry->current_raw = state.current_raw;
            entry->rx_timestamp_us = state.rx_timestamp_us;
            entry->speed_rad_s = state.motor_speed_rad_s;
            entry->position_rad = entry->model == DJI_MOTOR_GM6020 ?
                state.motor_single_turn_rad : state.motor_position_rad;
        }
    }
    (void)xQueueOverwrite(s_motor_test_queue, &snapshot);
}

/* 多个Host读取者获得各自副本，不取走结果、不更新接收年龄。 */
int MotorTest_GetSnapshot(MotorTestSnapshot_t *out)
{
    return s_motor_test_queue && out && xQueuePeek(s_motor_test_queue, out, 0u) == pdPASS;
}
