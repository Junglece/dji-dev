#ifndef APP_USER_SERVICE_ESC_SERVICE_H
#define APP_USER_SERVICE_ESC_SERVICE_H

#include <stdint.h>

#include "can_raw_slot.h"
#include "esc_messages.h"

/* 八路 PWM 电调服务：**唯一拥有 8 路目标脉宽**。
 *
 * 安全模型（用户 2026-10-03 定，本文与代码同源）：
 *   1) 上电/复位 = 1500 µs：EscPwmOut_Init 在启动 PWM 前先写安全值；
 *   2) **两条命令帧（0x130 与 0x131）都在 esc_timeout_ms（默认 100 ms）内刷新
 *      -> 8 路按命令输出**（这条链路的"输出许可"就是命令流的新鲜度，不再看相位门）；
 *   3) **任意一条命令 100 ms 内没有更新 -> 全机停车**：8 路目标与实际都回 1500，online=0。
 *
 * 数据流：
 *   CAN1 0x130/0x131（CAN 解析任务）-> EscService_OnCanFrame -> 目标脉宽（钳位后）
 *   1 kHz 控制拍（AppTasks_ControlStep）-> EscService_Step：
 *       判超时 -> 相位门 -> 写 8 路 CCR -> 读回实际 -> 发布 EscStateBB -> 发 0x132/0x133
 *   主机串口 0x51 -> EscService_BenchSetAll（不接 CAN 也能设，用于上电校准）
 *
 * 边界：不解析 CAN 帧字节（esc_codec 干）、不碰定时器寄存器（esc_pwm_out 干）、
 * 不裁决输出许可（SystemService_OutputAllowed 是唯一计算处）。 */

/* 目标全 = 零油门、计数清零、发布首份快照；调度器启动前调用安全。 */
void EscService_Init(void);

/* 由 CAN 解析任务在收到 0x130/0x131 时调用。非本模块 ID 的空帧会被忽略。 */
void EscService_OnCanFrame(const CanRawFrame_t *frame);

/* 由控制拍每 1 ms 调用一次（AppTasks_ControlStep）。 */
void EscService_Step(uint32_t now_us);

/* 0x51 台架直发：直接设定 8 路目标脉宽（仍然受输出许可与超时规则约束）。 */
void EscService_BenchSetAll(const EscBenchCommand_t *command);

#endif /* APP_USER_SERVICE_ESC_SERVICE_H */
