#ifndef APP_USER_APP_APP_TASKS_H
#define APP_USER_APP_APP_TASKS_H

#include <stdint.h>

/* 本 APP 的全部自有任务在这里**一次创建**：入口是 main.c 的 USER CODE 2，
 * 在 MX_FREERTOS_Init() 之前调用。FreeRTOS 的静态任务允许在调度器启动前创建。
 *
 * 为什么集中：任务对象、栈与优先级是"本工程由哪些任务组成"的事实，散在四个服务里
 * 创建会让启动链读不出来；集中后换业务只改本文件，服务模块只管自己的循环。
 * CubeMX 生成的 freertos.c 只保留 Spare 占位，不再持有任何业务任务。
 *
 * 创建成功只表示任务对象存在，不表示外设自检通过：各服务自己的初始化结果与诊断
 * 仍由各自的消费者检查（不要把"任务建好了"当成"传感器可靠"）。 */
int AppTasks_CreateAll(void);

/* ControlTick 的控制组合点：本工程"一拍"做什么。
 * 由 ControlTick 在任务上下文调用，now_us 是本拍节拍时间戳，dt_us 是实测周期
 * （首拍为 0，表示本拍不积分）。framework 不认识上层业务，组合只在本文件。 */
void AppTasks_ControlStep(uint32_t now_us, uint32_t dt_us);

/* 各任务入口就绪后由 SystemService 调用：注入控制组合并请求 ControlTick 放行。
 * 它不是"就绪管理框架"，只是把 APP 的组合交给框架的一次调用。 */
void AppTasks_StartControlTick(void);

#endif /* APP_USER_APP_APP_TASKS_H */
