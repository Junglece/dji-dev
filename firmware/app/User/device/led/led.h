/* LED实例按调用者提供的静态灯型执行，不包含应用阶段或GPIO细节。 */
#ifndef LED_H
#define LED_H

#include <stdint.h>
#include "board/board_gpio.h"

typedef struct
{
    uint8_t on;
    uint16_t duration_ms;
} LedStep_t;

typedef struct
{
    const LedStep_t *steps;
    uint16_t step_count;
    uint16_t repeats; /* 0表示持续循环，否则执行指定轮数。 */
} LedPattern_t;

/* 调用者静态分配；灯型及其步骤在播放期间须保持有效且不修改。 */
typedef struct
{
    BoardGpioId_e output;
    const LedPattern_t *pattern;
    uint32_t changed_ms;
    uint16_t step;
    uint16_t completed_repeats;
} Led_t;

/* 绑定逻辑输出并立即显示灯型第一步；led/pattern须有效，步骤数和持续时间须大于0。 */
void Led_Init(Led_t *led, BoardGpioId_e output, const LedPattern_t *pattern, uint32_t now_ms);
/* 立即从新灯型第一步开始，所有时间由同一调用者毫秒时基提供。 */
void Led_SetPattern(Led_t *led, const LedPattern_t *pattern, uint32_t now_ms);
/* 非阻塞推进最多一步；有限灯型结束时仅返回一次1，保持最后一步电平，后续返回0。 */
int Led_Tick(Led_t *led, uint32_t now_ms);

#endif
