/* 系统/OTA消息分派、升级阶段和存储结果映射。 */
#ifndef BOOTLOADER_USER_SERVICE_UPGRADE_SESSION_H
#define BOOTLOADER_USER_SERVICE_UPGRADE_SESSION_H

#include <stdint.h>

/* 串口升级会话，仅实现系统与OTA消息。失败保留查询及重新开始能力，不自动复位或重试。
 * IMAGE_BEGIN擦除完成后应答；IMAGE_END复核并提交成功后交回BootState跳转。 */

/* ERASING和VERIFYING同时表示待执行的长操作；下一轮Poll在主循环执行，执行期间会阻塞。 */
typedef enum
{
    UPGRADE_PHASE_WAITING = 0,   /* 等主机申请 */
    UPGRADE_PHASE_ERASING,       /* 待擦除：下一轮 Poll 擦除并回 IMAGE_BEGIN 响应 */
    UPGRADE_PHASE_RECEIVING,     /* 正在接收镜像数据块 */
    UPGRADE_PHASE_VERIFYING,     /* 待对账提交：下一轮 Poll 执行并回 IMAGE_END 响应 */
    UPGRADE_PHASE_FAILED,        /* 上一轮失败，等主机重新申请 */
    UPGRADE_PHASE_DONE           /* 升级成功，调用方应跳转 APP */
} UpgradePhase_e;

void           UpgradeSession_Init(void);   /* 挂接 USART1 接收并复位会话状态 */
UpgradePhase_e UpgradeSession_Poll(void);   /* 非阻塞；每轮最多处理一帧，返回当前阶段 */

#endif /* BOOTLOADER_USER_SERVICE_UPGRADE_SESSION_H */
