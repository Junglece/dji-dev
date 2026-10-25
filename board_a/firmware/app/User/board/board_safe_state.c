#include "board_safe_state.h"

#include "main.h"   /* IMU_CS_Pin / IMU_CS_GPIO_Port 由 CubeMX 生成 */

#include "board_pins.h"

#include "stm32f4xx_hal.h"

void Board_SafeState_Apply(void)
{
    /* 片选空闲 = 未选中（MPU6600 的 CS 低有效）。
     * A 板只有一颗 IMU，所以只有一个片选；C 板 BMI088 的两个片选与加热开关随器件一并移除。 */
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

    /* 两颗灯显式熄灭。为什么必须写：A 板 LED 是**低电平点亮**（见 shared/board_pins.h），
     * 而 CubeMX 生成的 gpio.c 上电把 LED_G/LED_R 都置低——按 A 板接法就是"两颗灯全亮"。
     * 绿灯随后由 AppLed_Init() 接管；红灯只有 SystemFault_ReportBootFault() 才会碰，
     * 不在这里熄掉就会一直亮着，把"红灯=失败"的语义毁掉（C 板是高电平点亮，没这个问题）。 */
#if (BOARD_LED_ACTIVE_HIGH != 0u)
    HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
#else
    HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_SET);
#endif
}
