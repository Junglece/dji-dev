/* 10ms系统维护：LED、按键和时间扩展。 */
#ifndef SYSTEM_TASK_SYSTEM_H
#define SYSTEM_TASK_SYSTEM_H

/* LED、按键和时间轴维护任务；不创建任务、不拥有应用阶段或控制许可。 */
void System_Task(void *argument);

#endif
