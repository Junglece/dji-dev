/* 独立按键实例：逻辑输入、消抖和短/长按事件，不决定业务动作。 */
#ifndef BUTTON_H
#define BUTTON_H

#include <stdint.h>
#include "board/board_gpio.h"

typedef enum
{
    BUTTON_EVENT_NONE = 0,
    BUTTON_EVENT_SHORT,
    BUTTON_EVENT_LONG
} ButtonEvent_e;

typedef struct
{
    BoardGpioId_e input;
    uint32_t debounce_ms;
    uint32_t long_press_ms;
} ButtonConfig_t;

/* 调用者静态分配，运行状态只由本设备维护。 */
typedef struct
{
    ButtonConfig_t config;
    uint32_t candidate_since_ms;
    uint32_t pressed_since_ms;
    uint8_t stable_down;
    uint8_t candidate;
    uint8_t long_reported;
} Button_t;

/* 复制配置，从当前逻辑输入开始消抖；button/config须有效，单位为毫秒。 */
void Button_Init(Button_t *button, const ButtonConfig_t *config, uint32_t now_ms);
/* 同一所有者周期调用；每次最多一个事件，长按只报一次，释放后不补短按。 */
ButtonEvent_e Button_Scan(Button_t *button, uint32_t now_ms);

#endif
