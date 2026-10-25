#ifndef SHARED_PROTOCOL_PROTOCOL_IDS_H
#define SHARED_PROTOCOL_PROTOCOL_IDS_H

#include <stdint.h>

/* 上位机与主控之间的通用消息协议（APP 与 Bootloader 共用同一帧信封）
 *
 * 分工：
 *   shared/protocol/frame.{h,c}   帧信封编解码（与消息内容无关）
 *   shared/protocol 下按域拆分的 *_messages 模块：各消息 payload 的字段定义与显式编解码
 *   本文件                        同步字、版本、号段、消息号、状态码、超时
 *   上位机 host_tool/protocol.py（与本仓库同级：stm32_firmware_and_tools/host_tool）镜像这些线上定义；
 *   shared/protocol 是固件侧真源；跨语言一致性以本文件末尾的"固定线格式向量"为准，
 *   上位机 --selfcheck 对同一向量逐字节断言。固件侧没有自动化断言，
 *   因此**改动线格式必须同时同步本节与上位机**，否则该断言会失败。
 *
 * Bootloader 只实现系统段与 OTA 段；调参/状态/遥测由 APP 实现（见下方号段预留）。
 */

#define PROTO_FRAME_MAGIC        0x5AA5u   /* 帧同步字（小端在线路上为 A5 5A） */
#define PROTO_VERSION            1u

#define PROTO_HEADER_BYTES       16u       /* 帧头固定长度 */
#define PROTO_CRC_BYTES          2u        /* 帧尾 CRC16(CCITT-FALSE) */
#define PROTO_MAX_PAYLOAD        1024u     /* 信封上限；OTA 数据块另约定 512 */
#define PROTO_FRAME_MAX_BYTES    (PROTO_HEADER_BYTES + PROTO_MAX_PAYLOAD + PROTO_CRC_BYTES)

#define PROTO_OTA_BLOCK_BYTES    512u      /* OTA 数据块上限；会话可选更小的4字节对齐块 */

/* ===== 消息号（msg_id）===== 
 * msg_id 是帧头 +2 位置在线传输的数字；PING / IMAGE_DATA 等是该数字的功能名称。
 * seq 是每次请求的帧序号，op_id 是一次升级的操作号，三者不要混用。
 * 0x00..0x7F 为请求/主动通知，0x80..0xFF 为对应响应。
 */
#define PROTO_SEG_SYSTEM         0x00u     /* ..0x0F 会话与系统 */
#define PROTO_SEG_OTA            0x10u     /* ..0x2F 镜像传输 */
#define PROTO_SEG_IDENTITY       0x30u     /* ..0x3F 设备识别/能力协商（预留未实现） */
#define PROTO_SEG_TUNING         0x40u     /* ..0x7F 调参/状态/遥测（当前只有状态查询） */
#define PROTO_RESPONSE_BIT       0x80u

#define PROTO_RESPONSE_ID(msg_id) ((uint8_t)((uint8_t)(msg_id) | PROTO_RESPONSE_BIT))
#define PROTO_IS_RESPONSE(msg_id) ((((uint8_t)(msg_id)) & PROTO_RESPONSE_BIT) != 0u)

/* 系统段 */
#define PROTO_MSG_SESSION_START  0x01u     /* 主机 -> BL：开始/重开升级会话 */
#define PROTO_MSG_ABORT          0x02u     /* 主机 -> BL：放弃本次会话 */
#define PROTO_MSG_PING           0x03u     /* 主机 -> 任一方：探测设备与协议版本 */
#define PROTO_MSG_ENTER_UPGRADE  0x05u     /* 主机 -> APP：请求进入升级 */

/* OTA 段 */
#define PROTO_MSG_IMAGE_BEGIN    0x10u     /* 主机 -> BL：镜像参数（响应在擦除完成后发出） */
#define PROTO_MSG_IMAGE_DATA     0x11u     /* 主机 -> BL：不超过协商上限的数据块，锁步 */
#define PROTO_MSG_IMAGE_END      0x12u     /* 主机 -> BL：复核并跳转 */
#define PROTO_MSG_SESSION_FAILED 0x13u     /* BL -> 主机（主动）：会话异常终止通知 */

/* 调参/状态/遥测段：只有 APP 实现，Bootloader 不认这些消息号。
 * 状态快照的字段布局在 shared/protocol/status_messages.h。 */
#define PROTO_MSG_STATUS_QUERY   0x40u     /* 主机 -> APP：读取状态快照（ProtoStatusSnapshot_t） */
#define PROTO_MSG_CONFIG_READ    0x41u     /* 主机 -> APP：读活动参数或源码默认值（tuning_messages.h） */
#define PROTO_MSG_CONFIG_WRITE   0x42u     /* 主机 -> APP：提交完整参数候选，全部合法才生效 */
#define PROTO_MSG_CONFIG_RESET   0x43u     /* 主机 -> APP：把源码默认值恢复到 RAM 活动值 */
#define PROTO_MSG_IMU_QUERY     0x44u     /* 主机 -> APP：读陀螺样本/计数，或请求重新标定零偏 */
#define PROTO_MSG_ATTITUDE_QUERY 0x45u     /* 主机 -> APP：读姿态快照，或跑估计器自检（P7.3） */
/* 0x46 曾用于控温，随 P7.4 一起退役（不要复用）。0x50-0x5F 留给电机/执行器。 */
#define PROTO_MSG_MOTOR_BENCH_QUERY 0x50u
#define PROTO_MSG_ESC_BENCH        0x51u   /* 主机 -> APP：台架直发 8 路脉宽 µs（esc_messages.h） */
#define PROTO_MSG_ESC_STATUS       0x52u   /* 主机 -> APP：读 8 路目标/实际脉宽与链路计数快照 */  /* 主机 -> APP：电机台架入口（P6a，本轮只读） */

/* ===== 状态码 ===== */
typedef enum
{
    PROTO_STATUS_OK            = 0x00,
    PROTO_STATUS_ERR_CRC16     = 0x01,   /* 帧 CRC 错：主机重发该帧 */
    PROTO_STATUS_ERR_MSG_ID    = 0x02,   /* 未知或不支持的消息号 */
    PROTO_STATUS_ERR_LENGTH    = 0x03,   /* payload 长度或对齐非法 */
    PROTO_STATUS_ERR_STATE     = 0x04,   /* 当前状态不接受该消息 */
    PROTO_STATUS_ERR_PARAM     = 0x05,   /* 字段取值非法（如块大小） */
    PROTO_STATUS_ERR_OP_ID     = 0x06,   /* 操作号不匹配 */
    PROTO_STATUS_ERR_OFFSET    = 0x07,   /* 偏移超前：value 返回期望偏移 */
    PROTO_STATUS_ERR_CONFLICT  = 0x08,   /* 重发块与设备内容不一致，或收尾声明与 IMAGE_BEGIN 不一致 */
    PROTO_STATUS_ERR_SIZE      = 0x09,   /* 镜像长度非法或未收全 */
    PROTO_STATUS_ERR_ERASE     = 0x0A,
    PROTO_STATUS_ERR_PROGRAM   = 0x0B,   /* 编程或写后读回失败 */
    PROTO_STATUS_ERR_CRC32     = 0x0C,   /* 整镜像 CRC 对账失败：value 返回实测 CRC32 */
    PROTO_STATUS_ERR_VECTOR    = 0x0D,   /* 初始 SP 或复位向量非法 */
    PROTO_STATUS_ERR_TIMEOUT   = 0x0E,   /* 单帧超时，会话取消 */
    PROTO_STATUS_ERR_INTERNAL  = 0x0F
} ProtoStatus_e;

/* ===== 超时（毫秒）===== */
#define PROTO_HOST_TIMEOUT_MS       3000u  /* 主机等普通响应 */
#define PROTO_HOST_ERASE_TIMEOUT_MS 30000u /* 主机等 IMAGE_BEGIN 响应（含擦除） */
#define PROTO_BL_FRAME_TIMEOUT_MS   2000u  /* BL 等一帧剩余字节；仅存在残帧时生效 */

/* ===== 固定线格式向量（真机捕获，改动线格式必须同步本节与上位机）=====
 * PING 请求：msg_id=0x03、status=0、seq=0x1234、length=0、op_id=0、value=0
 *   A5 5A 03 00 34 12 00 00 00 00 00 00 00 00 00 00 8F 2E
 * PING 响应：msg_id=0x83、status=0、seq=0x1234、length=4、payload={版本 1, 数据块 512}
 *   A5 5A 83 00 34 12 04 00 00 00 00 00 00 00 00 00 01 00 00 02 33 CE
 * 用途：帧头布局、小端序、CRC-16/CCITT-FALSE 三者的跨语言对照。
 *
 * STATUS_QUERY 请求：msg_id=0x40、status=0、seq=0x1234、length=0、op_id=0、value=0
 *   A5 5A 40 00 34 12 00 00 00 00 00 00 00 00 00 00 93 88
 * STATUS_QUERY 响应：msg_id=0xC0、status=0、seq=0x1234、length=84、构造快照
 *   A5 5A C0 00 34 12 54 00 00 00 00 00 00 00 00 00 E8 03 00 00 01 01 01 00 E8 03 00 00 00 00 00 00 FA 00 00 00 50 00 00 00 00 10 00 00 00 00 00 00 64 00 00 00 01 00 00 00 02 00 00 00 00 00 00 00 03 00 00 00 63 00 00 00 00 00 00 00 0A 00 00 00 0A 00 00 00 00 00 00 00 04 00 00 00 64 00 6E 00 5A 00 5F 00 00 84
 * CONFIG_READ 请求：msg_id=0x41、seq=0x1234、length=4、payload={which=1(默认值)}
 *   A55A410034120400000000000000000001000000B202
 * CONFIG_WRITE 请求：msg_id=0x42、seq=0x1234、length=12、payload={count=2, values=[1000, 25]}
 *   A55A420034120C00000000000000000002000000E8030000190000003EFC
 * CONFIG_READ 响应：msg_id=0xC1、seq=0x1234、length=16、payload={revision=3, dirty=1, which=0,
 *                   count=2, values=[1000, 25]}（三个调参消息共用这一种响应形状）
 *   A55AC1003412100000000000000000000300000001000200E8030000190000000B2A
 * 说明：前两条是真机捕获；STATUS_QUERY 与 CONFIG_* 是构造向量（字段取固定值），
 * 用途是把 status_messages.h 里 20 个字段的小端偏移逐字节钉住。
 * 上位机 --selfcheck 用同一组字段值重新编码后对这两条逐字节断言。
 */

/* ===== 固定线格式向量（P7.1~P7.3：IMU 与姿态；改动线格式必须同步本节与上位机）=====
 * 上游是 0x44 IMU_QUERY 与 0x45 ATTITUDE_QUERY 的请求/响应；字段偏移见 imu_messages.h、
 * attitude_messages.h。四条响应是 2026-09-22 从真机抓的原始线上字节
 * （上位机 tests/capture_wire_vectors.py 抓取，抓取时逐帧断言设备 CRC 与本端复算一致）；
 * 四条请求是构造向量（seq=0x1234、op_id=0、value=0）。上位机 --selfcheck 的断言方式是
 * "解码后再编码必须逐字节还原"，所以下面嵌的是设备实测值，不是人为设定的期望值。
 *
 * IMU_QUERY 请求 op=0（读样本）/ op=2（只读监视），各 22 字节：
 *   A5 5A 44 00 34 12 04 00 00 00 00 00 00 00 00 00
 *   00 00 00 00 90 74
 *   A5 5A 44 00 34 12 04 00 00 00 00 00 00 00 00 00
 *   02 00 00 00 F8 99
 * IMU_QUERY 响应 op=0：msg_id=0xC4、status=0、length=108（陀螺 0..55 与 P7.1 不变，56 起为加计与温度）
 *   A5 5A C4 00 34 12 6C 00 00 00 00 00 00 00 00 00
 *   3C DC 8D BA 70 93 0D 3A 12 28 07 BB 74 64 89 BA
 *   C6 52 9D BB 4B 4C AC 3B 6C 80 67 6A EA 03 00 00
 *   EC 94 5C 00 62 91 5C 00 00 00 00 00 8A 03 00 00
 *   45 16 F1 00 01 01 0F 00 BC 58 76 3E 20 E4 AB 3E
 *   85 0D 1A C1 EB 82 67 6A 71 02 00 00 59 81 94 00
 *   56 7C 94 00 04 05 00 00 00 00 00 00 00 00 00 42
 *   F1 51 02 00 00 00 00 00 01 1E 01 01 2D 00
 * IMU_QUERY 响应 op=2：length=24（栈水位、单次采样耗时 max 与 p50/p95）
 *   A5 5A C4 00 34 12 18 00 00 00 00 00 00 00 00 00
 *   96 01 28 A0 FC A7 00 00 2D 0E F1 00 2F 00 31 00
 *   22 00 23 00 00 00 00 00 57 D4
 * ATTITUDE_QUERY 请求 op=0（读快照）/ op=2（跑自检）：
 *   A5 5A 45 00 34 12 04 00 00 00 00 00 00 00 00 00
 *   00 00 00 00 A1 84
 *   A5 5A 45 00 34 12 04 00 00 00 00 00 00 00 00 00
 *   02 00 00 00 C9 69
 * ATTITUDE_QUERY 响应 op=0：msg_id=0xC5、status=0、length=52（四元数、欧拉、sample_ts、age、计数、flags）
 *   A5 5A C5 00 34 12 34 00 00 00 00 00 00 00 00 00
 *   DF F4 7F 3F F6 AD 88 BC 9C 3F FA 3B 75 21 E5 BA
 *   95 CE 08 BD 86 42 79 3C 68 D2 75 BB 85 8E 68 6A
 *   93 02 00 00 00 00 00 00 A0 91 5C 00 10 00 00 00
 *   00 01 01 00 31 DC
 * ATTITUDE_QUERY 响应 op=2：length=48（check_mask、两次运行的 quat_a/quat_b，必须逐位相同）
 *   A5 5A C5 00 34 12 30 00 00 00 00 00 00 00 00 00
 *   7F 00 00 00 00 00 00 00 C2 91 5C 00 00 00 00 00
 *   F8 C0 7E 3F 90 D9 88 3B 5F 9E C9 3D 8B 4A EB 3A
 *   F8 C0 7E 3F 90 D9 88 3B 5F 9E C9 3D 8B 4A EB 3A
 *   84 B2
 */

#endif /* SHARED_PROTOCOL_PROTOCOL_IDS_H */
