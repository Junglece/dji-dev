/* APP惯性双环的纯C PID参数与历史，不依赖电机库。 */
#ifndef GIMBAL_PID_H
#define GIMBAL_PID_H
#include <stdint.h>

typedef enum { GIMBAL_SPEED_PID = 0, GIMBAL_POSITION_PID = 1 } GimbalPidLoop_e;
typedef struct
{
    float kp, ki, kd;
    float derivative_tau_s;
} GimbalPidConfig_t;
typedef struct
{
    float integral, prev_measured, filtered_derivative;
    uint8_t have_prev;
} GimbalPid_t;

/* 主机元数据与写入口共用的允许范围，不代表适合实物的整定值。 */
#define GIMBAL_SPEED_KP_MAX 50.0f
#define GIMBAL_SPEED_KI_MAX 20.0f
#define GIMBAL_SPEED_KD_MAX 5.0f
#define GIMBAL_POSITION_KP_MAX 1000.0f
#define GIMBAL_POSITION_KI_MAX 1000.0f
#define GIMBAL_POSITION_KD_MAX 100.0f
#define GIMBAL_DERIVATIVE_TAU_MAX_S 1.0f

/* 检查完整增益组；非法参数不交给控制计算。 */
int GimbalPid_IsConfigValid(const GimbalPidConfig_t *config, GimbalPidLoop_e loop);
/* 清积分和测量微分历史，不存储或改变参数。 */
void GimbalPid_Reset(GimbalPid_t *pid);
/* 实测dt；period=0普通差值、2pi圆周差；输出限于±limit。 */
float GimbalPid_Step(GimbalPid_t *pid, const GimbalPidConfig_t *config, float target,
                 float measured, float dt_s, float limit, float period);
#endif
