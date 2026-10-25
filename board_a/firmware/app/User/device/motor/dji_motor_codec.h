#ifndef APP_USER_DEVICE_MOTOR_DJI_MOTOR_CODEC_H
#define APP_USER_DEVICE_MOTOR_DJI_MOTOR_CODEC_H

#include <stdint.h>

/* DJI 电机（M3508 / M2006 / GM6020 的 C620 等电调）CAN 报文编解码。
 * **纯 C，零 HAL / 零 FreeRTOS 依赖** —— 目的是让主机侧测试可以直接编译它。
 *
 * 为什么单独一层：报文是"位域 + 大端 + 缩放"的硬契约，也是最容易出静默错误的地方
 * （方向反了、慢 19.2 倍、大小端搞反），而它**不需要真机就能验证**。
 *
 * 本轮（P6a / T0）只做**原始量**：角度计数、转速 rpm、原始电流、温度。
 * **不做 SI 换算、不写死减速比**——那属于后续 Actuator Binding，必须等真机标定。
 *
 * 报文事实（实现前用官方 C 板例程与真机反馈核对）：
 *   控制（主机 -> 电调）：标准帧 ID 0x200（对应 ID 1-4）/ 0x1FF（对应 ID 5-8），8 字节，
 *     每 2 字节一个大端 i16 电流，量程 -16384..16384（具体安培数由电调固件决定，不在本层换算）。
 *   反馈（电调 -> 主机）：标准帧 ID = 0x200 + 电机 ID（ID 1-8 -> 0x201..0x208），8 字节：
 *     u16 BE 机械角度计数（0..8191，转子侧，一圈 8192）
 *     i16 BE 转速 rpm（转子侧，正负号 = 旋转方向）
 *     i16 BE 实际转矩电流（原始值，单位由电调决定）
 *     u8     温度（摄氏度）
 *     u8     保留（0）
 *
 * 注意 0x200 一帧同时覆盖 ID 1-4：只驱动 ID 1 时 data[2..7] 必须为 0，
 * 否则会误驱动总线上不存在的 ID 2-4。 */

/* 反馈帧 ID = BASE + 电机 ID（1..8）=> 0x201..0x208；控制帧是 0x200（ID 1-4）/ 0x1FF（ID 5-8）。
 * 台架第一轮就在这一行上栽了：BASE 写成 0x201，于是 Route 表变成 0x202..0x209，
 * 电调明明在发 0x201（诊断已抓到 StdId=0x201 DLC=8 IDE=0），却一条 Route 都不命中。 */
#define DJI_MOTOR_FEEDBACK_ID_BASE     0x200u
#define DJI_MOTOR_CONTROL_ID_LOW       0x200u   /* ID 1-4 共用 */
#define DJI_MOTOR_CONTROL_ID_HIGH      0x1FFu   /* ID 5-8 共用 */
#define DJI_MOTOR_FRAME_BYTES          8u
#define DJI_MOTOR_ANGLE_COUNTS_PER_REV 8192u
#define DJI_MOTOR_CURRENT_RAW_MAX      16384
#define DJI_MOTOR_CURRENT_RAW_MIN      (-16384)

/* ---- 固定向量（两侧共用：本文件是唯一真源，tests/dji_motor_codec_test.py 会解析下面这几行并逐字节断言）
 * 控制帧 0x200，四槽 [-16384, -1, 0, 16384]：        DJI_VECTOR_CTRL_FULL
 * 控制帧 0x200，只驱动 ID 1（[500, 0, 0, 0]），data[2..7] 必须全 0：DJI_VECTOR_CTRL_ID1
 * 控制帧钳位（请求 [20000, -20000, 32767, -32768] 全部钳到 ±16384）：DJI_VECTOR_CTRL_CLAMP
 * 反馈帧 0x201（angle=0x1234, rpm=-300, current=-1234, temp=42, rsv=0）：DJI_VECTOR_FB_ID1
 * 反馈帧边界（angle=8191, rpm=32767, current=-32768, temp=0, rsv=0）：DJI_VECTOR_FB_BOUND
 * 反馈帧全零：                                        DJI_VECTOR_FB_ZERO */
#define DJI_VECTOR_CTRL_FULL  "C000FFFF00004000"
#define DJI_VECTOR_CTRL_ID1   "01F4000000000000"
#define DJI_VECTOR_CTRL_CLAMP "4000C0004000C000"
#define DJI_VECTOR_FB_ID1     "1234FED4FB2E2A00"
#define DJI_VECTOR_FB_BOUND   "1FFF7FFF80000000"
#define DJI_VECTOR_FB_ZERO    "0000000000000000"

/* 一帧反馈的原始量（不做任何单位换算） */
typedef struct
{
    uint16_t angle_counts;      /* 0..8191，转子机械角计数 */
    int16_t  speed_rpm;         /* 转子转速，正负号有意义 */
    int16_t  current_raw;       /* 实际转矩电流原始值 */
    uint8_t  temperature_c;
    uint8_t  reserved;
} DjiMotorFeedbackRaw_t;

/* 8B 控制帧：四个槽各一个大端 i16。越界直接钳位到 ±16384（钳位次数由调用方统计，本层不记）。 */
void DjiMotor_PackControlFrame(uint8_t out[8], const int16_t current_raw[4]);

/* 8B 反馈帧 -> 原始量（输入长度由调用方保证为 8）。 */
void DjiMotor_UnpackFeedback(const uint8_t in[8], DjiMotorFeedbackRaw_t *out);

/* 组控制帧 ID：ID 1-4 -> 0x200，ID 5-8 -> 0x1FF，其余返回 0（非法）。 */
uint32_t DjiMotor_ControlFrameId(uint8_t motor_id);

/* 反馈帧 ID：ID 1-8 -> 0x200 + ID，其余返回 0。 */
uint32_t DjiMotor_FeedbackFrameId(uint8_t motor_id);

#endif /* APP_USER_DEVICE_MOTOR_DJI_MOTOR_CODEC_H */
