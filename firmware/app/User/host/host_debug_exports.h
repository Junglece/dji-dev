/* 本APP的变量导出目录和只读取样/所有者写入适配。 */
#ifndef HOST_DEBUG_EXPORTS_H
#define HOST_DEBUG_EXPORTS_H
/* 只在启动组合点调用。新增/删除导出项不改变其原模块的数据所有权。 */
int HostDebugExports_Init(void);
#endif
