/* TIM7释放的控制任务，执行顺序在本文件显式列出。 */
#ifndef APP_USER_TASK_CONTROL_H
#define APP_USER_TASK_CONTROL_H

/* APP集中创建的整机控制任务；TIM7通知每拍，参数未使用。 */
void Control_Task(void *argument);

#endif
