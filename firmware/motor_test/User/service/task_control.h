/* TIM7释放的控制任务，执行顺序在本文件显式列出。 */
#ifndef SERVICE_TASK_CONTROL_H
#define SERVICE_TASK_CONTROL_H

/* System集中创建的业务控制任务；TIM7通知每拍，参数未使用。 */
void Control_Task(void *argument);

#endif
