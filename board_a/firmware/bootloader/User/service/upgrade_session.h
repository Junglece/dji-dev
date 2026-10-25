#ifndef BOOTLOADER_USER_SERVICE_UPGRADE_SESSION_H
#define BOOTLOADER_USER_SERVICE_UPGRADE_SESSION_H

#include <stdint.h>

/* 串口升级会话（UART7，921600 8N1）
 *
 * 2026-09-25 由 115200 提速到 921600：帧格式、状态机与重试语义都没变，变的是接收
 * 余量——256B 环形缓冲在 921600 下约 2.8ms 填满，单字节中断约每 10.8us 一次
 * （180 MHz 下约 1950 个周期一次）。溢出与中断负荷按 A 板交接做上板实测。
 *
 * 协议：shared/protocol 下的通用帧信封与号段。Bootloader 只实现系统段与 OTA 段；
 *       调参/状态/遥测由 APP 侧的 host_link 实现，本模块不应被扩张成业务协议。
 *
 * 语义（ADR-004/013）：
 *   - 会话由主机发起，可反复重来。失败后 BL 原地等待，不复位、不跳 APP、不自动重试。
 *   - IMAGE_BEGIN 的响应在"覆盖到的扇区擦除完成"之后才发出，因此主机在擦除期间不得发送数据。
 *   - 会话异常终止时 BL 主动发 SESSION_FAILED，随后回到等待状态。
 *   - 成功时最后一个响应发完（HAL_UART_Transmit 等 TC）后交回调用方，由调用方跳转 APP。
 */

/* 阶段既是"当前在哪"，也是"下一轮要做什么"：
 *   ERASING / VERIFYING 表示"已决定、等下一轮 Poll 执行"（两个操作都很慢，
 *   先让调用方拿到阶段刷灯效）。因此本模块只有一个状态变量，没有 pending 变量。 */
typedef enum
{
    UPGRADE_PHASE_WAITING = 0,   /* 等主机申请 */
    UPGRADE_PHASE_ERASING,       /* 待擦除：下一轮 Poll 擦除并回 IMAGE_BEGIN 响应 */
    UPGRADE_PHASE_RECEIVING,     /* 正在接收镜像数据块 */
    UPGRADE_PHASE_VERIFYING,     /* 待对账提交：下一轮 Poll 执行并回 IMAGE_END 响应 */
    UPGRADE_PHASE_FAILED,        /* 上一轮失败，等主机重新申请 */
    UPGRADE_PHASE_DONE           /* 升级成功，调用方应跳转 APP */
} UpgradePhase_e;

void           UpgradeSession_Init(void);   /* 挂接 UART7 接收并复位会话状态 */
UpgradePhase_e UpgradeSession_Poll(void);   /* 非阻塞；每轮最多处理一帧，返回当前阶段 */

#endif /* BOOTLOADER_USER_SERVICE_UPGRADE_SESSION_H */
