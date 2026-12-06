/* 本APP的初始化清单和全部静态任务资源，不执行控制循环。 */
#ifndef SYSTEM_STARTUP_H
#define SYSTEM_STARTUP_H

/* main调度器前调用一次；非必要功能失败跳过，主机基础对象/收发失败返回0。 */
int SystemStartup_InitAndCreateTasks(void);

#endif
