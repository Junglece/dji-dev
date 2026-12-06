/* 达妙4310/4340的经典CAN控制实例；闭环由电调执行。 */
#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include <stdint.h>
#include "dm_motor_can_ids.h"
#include "FreeRTOS.h"
#include "queue.h"

#define DM_MOTOR_KP_MAX 500.0f
#define DM_MOTOR_KD_MAX 5.0f
#define DM_MOTOR_FEEDBACK_TIMEOUT_US 100000u
#define DM_MOTOR_STATUS_DISABLED 0u
#define DM_MOTOR_STATUS_ENABLED 1u

/* 必须与该台电调读出的PMAX/VMAX/TMAX一致，不是机构限位。 */
typedef struct
{
    float position_rad, speed_rad_s, torque_nm; /* 各字段的正量程，编码范围为正负此值。 */
} DmMotorRange_t;

/* 模式值为控制帧ID的固定偏移；电调CTRL_MODE寄存器分别为1、2、3。 */
typedef enum
{
    DM_MOTOR_MODE_MIT = 0x000u,
    DM_MOTOR_MODE_POSITION_SPEED = 0x100u,
    DM_MOTOR_MODE_SPEED = 0x200u
} DmMotorMode_e;

/* Service选择总线、装配位、读回的量程和固定模式。 */
typedef struct
{
    uint8_t bus; /* 0=CAN1，1=CAN2；使用经典CAN标准帧。 */
    uint8_t slot; /* 0..7，ESC_ID和MST_ID由装配位派生。 */
    DmMotorRange_t range;
    DmMotorMode_e mode;
} DmMotorConfig_t;

/* 电调协议参考及正方向；rad、rad/s、Nm。不再除电机内置减速比。 */
typedef struct
{
    float position_rad, speed_rad_s;
    float kp, kd; /* MIT刚度/阻尼增益，不是C板串级PID的同名增益。 */
    float feedforward_torque_nm;
} DmMotorMit_t;

typedef struct
{
    float position_rad, max_speed_rad_s;
} DmMotorPosition_t;

typedef struct
{
    uint8_t enabled;
    union
    {
        DmMotorMit_t mit;
        DmMotorPosition_t position;
        float speed_rad_s;
    } target; /* 按实例配置的固定模式解释。 */
} DmMotorRequest_t;

typedef struct
{
    uint32_t rx_timestamp_us; /* 原CAN到达时间；读取不会刷新。 */
    float position_rad, speed_rad_s, torque_nm; /* 电调反馈；torque不是外部力矩传感器测量。 */
    uint8_t mos_temperature_c, coil_temperature_c;
    uint8_t status; /* 原状态码：0失能、1使能，其余不许可输出。 */
} DmMotorState_t;

/* APP分配静态实例；private_字段仅由库访问。 */
typedef struct
{
    DmMotorConfig_t private_config;
    QueueHandle_t private_request_queue;
    StaticQueue_t private_request_queue_buffer;
    uint8_t private_request_storage[sizeof(DmMotorRequest_t)];
    QueueHandle_t private_state_queue;
    StaticQueue_t private_state_queue_buffer;
    uint8_t private_state_storage[sizeof(DmMotorState_t)];
} DmMotor_t;

/* 调度器前占用唯一的总线/装配位并初始化静态实例；初始失能，不发CAN。 */
int DmMotor_Init(DmMotor_t *motor, const DmMotorConfig_t *config);
/* 三个setter均要求实例模式匹配；非法输入不覆盖请求。
 * MIT有限值在打包时裁剪到协议范围。 */
int DmMotor_SetMit(DmMotor_t *motor, const DmMotorMit_t *target);
/* 发布原生位置速度请求；限速为正的绝对值，单位rad/s。 */
int DmMotor_SetPosition(DmMotor_t *motor, float position_rad, float max_speed_rad_s);
/* 发布原生速度请求；有符号目标，单位rad/s。 */
int DmMotor_SetSpeed(DmMotor_t *motor, float speed_rad_s);
/* 提交失能请求，下次Submit发送FD；不是保持当前位置。 */
void DmMotor_Disable(DmMotor_t *motor);
/* 提交只读状态刷新；可在失能或实例初始化前调用。同总线多个查询逐台等待回帧。 */
int DmMotor_RequestFeedback(uint8_t bus, uint16_t command_id);
/* 现有控制任务调用：读取Board最新帧、解码并发布；返回1不代表新帧或在线。 */
int DmMotor_UpdateFeedback(DmMotor_t *motor);
/* 按固定模式ID提交一帧：有效请求和许可下，新鲜状态0发FC、状态1发目标，其余发FD。
 * Service到提交时刻调用一次；now_us在更新反馈后读取。返回1表示Board接纳。 */
int DmMotor_Submit(DmMotor_t *motor, uint32_t now_us, int output_enabled);
/* 读取活动请求副本，不运行控制或发送。 */
int DmMotor_GetRequest(DmMotor_t *motor, DmMotorRequest_t *out);
/* 读取完整反馈副本；首帧前返回0，消费者用原时间判断年龄。 */
int DmMotor_GetState(DmMotor_t *motor, DmMotorState_t *out);

#endif
