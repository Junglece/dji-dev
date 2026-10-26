/* 独立大疆电机：配置、请求、反馈、输出及公开调用入口。 */
#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include "transport_dji_motor.h"
#include "control_pid.h"
#include "power_dji_motor.h"
#include "FreeRTOS.h"
#include "queue.h"

/* 单位与参考约定：角度rad、角速度rad/s、时间us、温度degC、功率W。
 * ROTOR_SIDE沿编码器正方向；SHAFT_SIDE按direction/gear_ratio换算。
 * 连续角以启动首个反馈为0；单圈角是编码器绝对角[0,2pi)，不以启动归零。
 * effort是装配输出包线的比例；raw是协议整数，均不直接表示实测电流/力矩。 */

/* ===== 控制选择与参数 ===== */
typedef enum
{
    DJI_MOTOR_STOP = 0,
    DJI_MOTOR_SPEED = 1,
    DJI_MOTOR_POSITION = 2,
    DJI_MOTOR_EFFORT = 3
} DjiMotorMode_e;
typedef enum
{
    DJI_MOTOR_ROTOR_SIDE = 0,
    DJI_MOTOR_SHAFT_SIDE = 1
} DjiMotorControlSide_e;
typedef enum
{
    DJI_MOTOR_POSITION_CONTINUOUS = 0,
    DJI_MOTOR_POSITION_SINGLE_TURN = 1 /* 转子单圈绝对角；误差及测量差取最短圆周差。 */
} DjiMotorPositionFeedback_e;

/* 初始化配置：实物绑定和所选参数由APP填写，运行期不重绑硬件。 */
typedef struct
{
    /* 通信绑定。esc_id为实体电调ID，不是CAN报文ID。 */
    uint8_t bus; /* 1=CAN1，2=CAN2。 */
    DjiMotorModel_e model;
    uint8_t esc_id;
    DjiMotorDriveMode_e drive_mode;
    /* 机械关系；gear_ratio=0时输出轴量不可用，只能控制转子侧。 */
    int8_t direction; /* 输出轴相对转子的正方向，+1/-1；不改变转子反馈。 */
    float gear_ratio; /* 转子转角/输出轴转角，正数；0表示未知。 */
    float shaft_zero_rad; /* 输出轴rad零偏；输出轴连续角换算后减去此值。 */
    /* 两环使用同一控制侧；单圈绝对角只支持转子侧。 */
    DjiMotorControlSide_e control_side;
    DjiMotorPositionFeedback_e position_feedback;
    float max_speed_rad_s, max_position_rad; /* 控制侧目标绝对值上限；机构行程另由业务约束。 */
    float position_speed_limit_rad_s; /* 位置外环输出速度上限。 */
    int16_t max_command_raw; /* effort=1对应的raw幅值，不能超过所选型号/驱动模式协议上限。 */
    DjiMotorPidConfig_t speed_pid, position_pid;
    const DjiMotorPowerModel_t *power_model; /* 共享静态模型，NULL表示不使用组功率功能。 */
} DjiMotorConfig_t;

/* ===== 活动请求与公开结果：队列按值复制完整结构 ===== */
typedef struct
{
    DjiMotorMode_e mode;
    float target_speed_rad_s, target_position_rad, target_effort; /* 控制侧速度/位置目标及-1..1直接输出。 */
    DjiMotorPidConfig_t speed_pid, position_pid;
} DjiMotorControlData_t;
typedef struct
{
    DjiMotorMode_e mode;
    float speed_rad_s, position_rad, effort; /* 与ControlData目标同单位、同参考及同正方向。 */
} DjiMotorRequest_t;

/* GetState成功即有基本反馈；有效位仅描述可选的输出轴/温度字段。 */
#define DJI_MOTOR_STATE_VALID_SHAFT       (1u << 0)
#define DJI_MOTOR_STATE_VALID_TEMPERATURE (1u << 1)
typedef struct
{
    uint32_t rx_timestamp_us; /* 原CAN接收时间，重复读取不刷新年龄。 */
    uint32_t feedback_reads; /* 成功解析次数，可包含同一帧的重复读取。 */
    uint32_t valid_mask;
    /* 原始反馈及转子量：连续角以首个合法样本为0，单圈角不归零。 */
    uint16_t encoder_counts; /* 单圈协议计数，当前型号均为0..8191。 */
    int16_t current_raw; /* 协议原值，不冒充A或Nm。 */
    int64_t motor_position_counts;
    float motor_position_rad, motor_single_turn_rad, motor_speed_rad_s;
    /* 输出轴角=direction*转子连续角/gear_ratio-shaft_zero_rad。 */
    float shaft_position_rad, shaft_speed_rad_s; /* 有效性由VALID_SHAFT标记；上电首帧角为-shaft_zero_rad。 */
    float temperature_c;
} DjiMotorStateData_t;
typedef struct
{
    uint32_t timestamp_us; /* 控制计算时间，不是CAN发送完成时间。 */
    float speed_reference_rad_s; /* 控制侧rad/s；位置外环输出或速度目标，STOP/EFFORT时为0。 */
    float effort_before_power_limit, effort_after_power_limit; /* -1..1，不代表物理力矩。 */
    int16_t command_before_power_limit_raw, command_after_power_limit_raw; /* 协议正方向的raw；输出轴控制已含direction。 */
    uint8_t online;
} DjiMotorOutputData_t;

/* ===== 静态实例存储：APP分配，private_成员只由库访问 ===== */
typedef struct
{
    DjiMotorConfig_t private_config;
    /* 每条队列的句柄、控制块、存储放在一起；Control队列是唯一活动请求。 */
    QueueHandle_t private_control_queue;
    StaticQueue_t private_control_queue_buffer;
    uint8_t private_control_storage[sizeof(DjiMotorControlData_t)];
    QueueHandle_t private_state_queue;
    StaticQueue_t private_state_queue_buffer;
    uint8_t private_state_storage[sizeof(DjiMotorStateData_t)];
    QueueHandle_t private_output_queue;
    StaticQueue_t private_output_queue_buffer;
    uint8_t private_output_storage[sizeof(DjiMotorOutputData_t)];
    /* 反馈更新、PID和CAN提交由同一控制任务顺序持有。 */
    DjiMotorStateData_t private_feedback_state;
    DjiMotorOutputData_t private_output;
    DjiMotorPid_t private_speed_pid, private_position_pid;
    /* CAN映射、编码器展开历史及初始化状态。 */
    uint16_t private_rx_id, private_tx_id;
    uint8_t private_command_slot;
    uint8_t private_initialized, private_have_encoder;
} DjiMotor_t;

/* ===== 可选功率组：按APP成员分组，不等同于CAN四槽命令组 ===== */
typedef struct
{
    DjiMotor_t *const *motors;
    uint8_t count;
    uint8_t enabled; /* 0只预测，1应用limit_w；不授予电机输出权限。 */
    float limit_w; /* 全组模型功率预算，W，不是每台预算。 */
} DjiMotorPowerGroup_t;
typedef struct
{
    float requested_w, applied_w; /* 限前/限后模型功率，不是功率计读数。 */
    float scale;
    uint8_t online_count;
    uint8_t valid; /* 全部成员在线。 */
    uint8_t feasible; /* 启用限制时预算是否存在可行解。 */
} DjiMotorPowerResult_t;

/* ===== 初始化：调度器启动前调用，不运行控制或发送CAN ===== */
/* 复制并校验配置，创建队列，初始化两环，发布STOP和零输出。 */
int DjiMotor_Init(DjiMotor_t *motor, const DjiMotorConfig_t *config);
/* 一次配置本APP全部电机的CAN命令组；列表和实例须为静态存储。 */
int DjiMotor_ConfigureCanGroups(DjiMotor_t *const *motors, uint8_t count);

/* ===== 请求设置：只改活动RAM，不立即计算或发送 ===== */
/* 选择速度单环，目标rad/s，单位侧由control_side固定。 */
int DjiMotor_SetSpeed(DjiMotor_t *motor, float speed_rad_s);
/* 选择位置—速度串级：连续角采用控制侧参考，单圈绝对角须在[0,2pi)；不是度。 */
int DjiMotor_SetPosition(DjiMotor_t *motor, float position_rad);
/* 给-1..1直接输出；正方向随control_side，仍经过在线/许可/包线，不接收Nm或A。 */
int DjiMotor_SetEffort(DjiMotor_t *motor, float effort);
/* 改为STOP并保留目标/增益，下一控制拍零输出。 */
void DjiMotor_Stop(DjiMotor_t *motor);
/* 原子提交模式和全部目标，保留原PID参数。 */
int DjiMotor_SetRequest(DjiMotor_t *motor, const DjiMotorRequest_t *request);
/* 修改指定环的增益，不自动重置积分/微分历史。 */
int DjiMotor_SetPid(DjiMotor_t *motor, DjiMotorPidLoop_e loop, const DjiMotorPidConfig_t *config);

/* ===== 每拍：反馈→单台计算→可选功率处理→完整CAN组提交 ===== */
/* 解析最新DLC8反馈；同一帧可重复读取，返回1表示成功解析而非新帧。 */
int DjiMotor_UpdateFeedback(DjiMotor_t *motor);
/* 用编码器反馈及实测dt_us计算单台；禁止/STOP/离线/首拍dt=0时归零。 */
void DjiMotor_ControlStep(DjiMotor_t *motor, uint32_t now_us, uint32_t dt_us, int output_enabled);
/* 所有成员计算后缩放本拍输出；参数非法返回0且不改输出，不运行PID或发送。 */
int DjiMotor_LimitGroupPower(const DjiMotorPowerGroup_t *group, DjiMotorPowerResult_t *result);
/* 提交本总线完整命令组，不等待硬件；许可0强制整组零输出。 */
int DjiMotor_SubmitCanGroups(uint8_t bus, int output_enabled);

/* ===== 只读副本：不取走队列数据，不触发采样、计算或发送 ===== */
/* 复制当前模式、目标和活动PID。 */
int DjiMotor_GetControl(DjiMotor_t *motor, DjiMotorControlData_t *out);
/* 复制反馈，首帧前失败；成功不表示在线，消费者用原rx_timestamp_us判断年龄。 */
int DjiMotor_GetState(DjiMotor_t *motor, DjiMotorStateData_t *out);
/* 复制最新计算输出；不代表硬件已执行。 */
int DjiMotor_GetOutput(DjiMotor_t *motor, DjiMotorOutputData_t *out);
#endif
