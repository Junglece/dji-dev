#ifndef APP_USER_DEVICE_PWM_ESC_PWM_OUT_H
#define APP_USER_DEVICE_PWM_ESC_PWM_OUT_H

#include <stdint.h>

/* 8 路 PWM 电调输出（器件层）。
 *
 * 通道顺序就是协议顺序：
 *   ch1..ch4 = TIM4_CH1..CH4 = PD12/PD13/PD14/PD15
 *   ch5..ch8 = TIM5_CH1..CH4 = PH10/PH11/PH12/PI0
 *
 * 时基 1 MHz（PSC=89，APB1 定时器 90 MHz），ARR=2499 -> 400 Hz，
 * 于是 1 个计数 = 1 µs，**CCR 就是脉宽微秒数**（1000..2000）。
 *
 * 本层只做一件事：把脉宽写进 CCR / 从 CCR 读回来。
 * 不认识 CAN、不认识“油门”、不建任务、不判超时——那些在 esc_service。
 * 8 路不做主从相位同步：每路电调只看自己的脉宽，不需要同相。 */

#define ESC_PWM_OUT_CHANNELS 8u
#define ESC_PWM_OUT_SAFE_US  1500u   /* 零油门/安全脉宽 */

/* 上电/复位/进 Bootloader 的统一动作：8 路先写安全脉宽再启动输出。
 * 必须在 MX_TIM4_Init/MX_TIM5_Init 之后、调度器启动之前调用（main 的 USER CODE 2）。
 * 重复调用安全（已启动时只重写安全脉宽）。 */
void EscPwmOut_Init(void);

/* 写一路脉宽（µs）。channel 从 0 开始；越界忽略（钳位与计数由调用方负责）。 */
void EscPwmOut_SetPulseUs(uint8_t channel, uint16_t pulse_us);

/* 读回实际 CCR（µs）——0x132/0x133 回传用的就是这个值，不是目标值。 */
uint16_t EscPwmOut_GetPulseUs(uint8_t channel);

/* 8 路一起写：同一拍的 8 个目标值一次性落地。 */
void EscPwmOut_SetAllPulseUs(uint16_t pulse_us);

#endif /* APP_USER_DEVICE_PWM_ESC_PWM_OUT_H */
