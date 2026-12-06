/* 统一操作意图；模式和速度由输入解释产生，各业务只读副本。 */
#ifndef OPERATOR_COMMAND_H
#define OPERATOR_COMMAND_H
#include <stdint.h>

typedef enum
{
    OPERATOR_STOP = 0,
    OPERATOR_FREE = 1,
    OPERATOR_FOLLOW = 2,
    OPERATOR_SPIN = 3
} OperatorMode_e;

typedef enum
{
    OPERATOR_SHOOTER_OFF = 0,
    OPERATOR_SHOOTER_SPIN,
    OPERATOR_SHOOTER_FEED
} OperatorShooter_e;

typedef struct
{
    uint32_t timestamp_us;       /* 保留输入来源时间，不以解释时刻续期。 */
    float yaw_rate_rad_s, pitch_rate_rad_s;
    float vx_mm_s, vy_mm_s;       /* 云台坐标系，前正、左正。 */
    float wz_mrad_s;              /* 人工旋转意图；跟随闭环由底盘命令业务计算。 */
    OperatorMode_e mode;
    OperatorShooter_e shooter;
    uint8_t remote_online;
} OperatorCommand_t;

/* 调度器前创建长度1静态操作队列，不创建任务。 */
void OperatorCommand_Init(void);
/* 控制拍唯一生产者：解释当前DBUS输入并发布；更换输入来源只改本模块。 */
void OperatorCommand_Step(uint32_t now_us);
/* 各业务Peek完整副本，不取走队列内容。 */
int OperatorCommand_GetOutput(OperatorCommand_t *out);
#endif
