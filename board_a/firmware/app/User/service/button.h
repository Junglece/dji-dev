#ifndef APP_USER_SERVICE_BUTTON_H
#define APP_USER_SERVICE_BUTTON_H

#include <stdint.h>

/* 按键服务：板级按键的消抖与语义事件。
 *
 * 职责边界（board/service 的分界）：
 *   属于 board 的事实：按键在哪根脚、按下是什么电平、引脚内部上拉与否
 *                       —— 全部来自 shared/board_pins.h，本模块不写死数值；
 *   属于本模块的策略：消抖时间、短按/长按判定、事件的产生；
 *   属于调用方的解释：把 LONG 理解成"进 Bootloader"（将来还有维护菜单）。
 *   本模块只回答"按键发生了什么"，不回答"该做什么"。
 *
 * 时间来源：由调用方传入 now_ms（单调毫秒），本模块不自己取时间，
 * 便于在没有系统时基的场合复用与测试。 */

typedef enum
{
    BUTTON_EVENT_NONE = 0,
    BUTTON_EVENT_SHORT,   /* 消抖后按下、并在到达长按阈值前释放 */
    BUTTON_EVENT_LONG     /* 持续按住达到长按阈值：按住期间只产生一次，不重复 */
} ButtonEvent_e;

/* 消抖基线 30ms、长按 2000ms；与 Bootloader 侧“上电长按 2 秒”一致。 */
#define BUTTON_DEBOUNCE_MS  30u
#define BUTTON_LONG_MS      2000u

void          Button_Init(uint32_t now_ms);
ButtonEvent_e Button_Scan(uint32_t now_ms);   /* 周期调用；每次最多返回一个事件 */

#endif /* APP_USER_SERVICE_BUTTON_H */
