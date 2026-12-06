/* 步兵比赛UI：现有控制拍末调用，实际绘图通过裁判Device提交。 */
#ifndef INFANTRY_UI_H
#define INFANTRY_UI_H
#include <stdint.h>
/* 调度器前初始化私有画面状态，不创建任务或启动外设。 */
void InfantryUi_Init(void);
/* 非阻塞，内部限制34ms最小发送间隔；只使用真实来源，不控制机构。 */
void InfantryUi_Step(uint32_t now_us);
#endif
