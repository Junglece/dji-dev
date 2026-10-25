/* 本APP的初始化清单和全部静态任务资源，不执行控制循环。 */
#ifndef SYSTEM_STARTUP_H
#define SYSTEM_STARTUP_H

/* USART6用途由本APP选择：1接常规裁判，0释放给图传等其他Device。
 * 切换时同步修改.ioc波特率并生成；图传解析尚未接入，不能同时绑定两个接收者。 */
#ifndef SYSTEM_USART6_REFEREE_ENABLED
#define SYSTEM_USART6_REFEREE_ENABLED 1
#endif

/* 仅main调度器前调用一次，不支持重建；非必要功能失败跳过，主机失败返回0。 */
int SystemStartup_InitAndCreateTasks(void);

#endif
