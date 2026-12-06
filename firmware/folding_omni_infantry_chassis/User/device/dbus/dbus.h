/* DBUS完整输入及任务读取的公开接口。 */
#ifndef DBUS_H
#define DBUS_H

#include <stdint.h>

#define DBUS_FRAME_BYTES 18u
#define DBUS_CHANNEL_RANGE 660
#define DBUS_SWITCH_UP 1u
#define DBUS_SWITCH_DOWN 2u
#define DBUS_SWITCH_MIDDLE 3u
#define DBUS_INPUT_TIMEOUT_US 100000u

/* 一帧完整输入。ch0为右摇杆横向；拨杆值UP=1/DOWN=2/MIDDLE=3。 */
typedef struct
{
    uint32_t timestamp_us;
    uint32_t sequence;
    int16_t channel[4]; /* 中点1024已扣除，正常范围-660..660 */
    int16_t wheel;
    uint8_t switch_left;
    uint8_t switch_right;
    int16_t mouse[3];
    uint8_t mouse_left, mouse_right;
    uint16_t keyboard;
} DbusOutput_t;

typedef struct
{
    uint32_t frames;
    uint32_t rejected_windows;
    uint32_t lost_bytes;
    uint32_t hal_errors;
    uint32_t start_failures;
    uint32_t stack_free_words;
} DbusDiag_t;

/* 调度器前创建结果队列，不创建任务。 */
int Dbus_InitOutput(void);
/* APP集中创建的接收/解析任务，argument指向APP静态保存的const BoardUartId_e逻辑编号。 */
void Dbus_Task(void *argument);
/* Peek最近合法完整帧；首次发布前失败，年龄由消费者检查。 */
int Dbus_GetOutput(DbusOutput_t *out);
/* 复制接收/解码诊断，不影响输出许可。 */
void Dbus_GetDiagnostics(DbusDiag_t *out);

#endif
