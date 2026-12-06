/* CAN2电机测试：静态实例、RAM请求、1kHz控制及完整结果副本。 */
#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H
#include "device/dji_motor/dji_motor.h"

#define MOTOR_TEST_SLOTS 8u
/* 0x52操作编号；STOP/RESUME分别为零速暂停与恢复原模式/目标。 */
typedef enum
{
    MOTOR_TEST_ADD = 1, MOTOR_TEST_REMOVE, MOTOR_TEST_TARGET,
    MOTOR_TEST_SPEED_PID, MOTOR_TEST_POSITION_PID, MOTOR_TEST_STOP, MOTOR_TEST_STOP_ALL,
    MOTOR_TEST_MODE, MOTOR_TEST_RESUME, MOTOR_TEST_RESUME_ALL
} MotorTestOperation_e;
typedef struct
{
    uint8_t operation, model, slot, mode; /* model沿用DjiMotorModel_e；mode=1速度、2位置。 */
    float target; /* 转子侧：速度rad/s、单圈位置rad；仅TARGET操作使用。 */
    DjiMotorPidConfig_t pid;
} MotorTestCommand_t;
typedef struct
{
    uint8_t configured, model, mode, running; /* running为业务已启动，零速制动暂停时为0。 */
    uint8_t have_feedback;
    uint32_t rx_timestamp_us; /* 原始反馈接收时间，读取快照不续期。 */
    float target, speed_rad_s, position_rad;
    int16_t command_raw, current_raw; /* 本拍待发命令和协议反馈电流原值，用于台架诊断。 */
    DjiMotorPidConfig_t speed_pid, position_pid;
} MotorTestEntry_t;
typedef struct
{
    uint32_t timestamp_us;
    MotorTestEntry_t entries[MOTOR_TEST_SLOTS];
} MotorTestSnapshot_t;
/* Prepare fixed addresses and one length-one snapshot queue; no motors initialized. */
int MotorTest_Init(void);
/* 仅Control任务调用，不等待串口；返回0成功、4状态拒绝、5参数错误、8已占用。
 * STOP允许离线，RESUME仅恢复在线条目；RESUME_ALL跳过离线暂停项。 */
uint8_t MotorTest_Apply(const MotorTestCommand_t *command);
/* 仅Control任务：逐台反馈→控制→发布；CAN提交由task_control执行。 */
void MotorTest_Step(uint32_t now_us, uint32_t dt_us, int output_enabled);
/* Host复制完整结果，失败不改out；来源时间不续期。 */
int MotorTest_GetSnapshot(MotorTestSnapshot_t *out);
#endif
