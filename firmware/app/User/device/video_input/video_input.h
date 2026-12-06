/* VT03/VT13固定21B遥控协议；只发布输入，不解释运动或UI业务。 */
#ifndef VIDEO_INPUT_H
#define VIDEO_INPUT_H
#include <stdint.h>

#define VIDEO_INPUT_TIMEOUT_US 100000u
typedef struct
{
    uint32_t timestamp_us; /* 合法帧解析完成时刻，us；读取不续期，年龄按uint32_t差值计算。 */
    int16_t channel[4], wheel; /* 中点1024已扣除，-660..660；ch0右X/1右Y/2左Y/3左X。 */
    int16_t mouse[3]; /* [0]=X、[1]=Y、[2]=滚轮；协议有符号原始量，不换算角度或积分。 */
    /* bit0..15依次为W,S,A,D,Shift,Ctrl,Q,E,R,F,G,Z,X,C,V,B；1表示当前按下。 */
    uint16_t keyboard;
    /* 下标与keyboard位号一致，累计观察到的0→1；uint16_t按65536回绕。
     * 消费者以uint16_t差值取增量；首次、断流或UART恢复后的首帧只建基线。 */
    uint16_t press_count[16];
    uint8_t switch_position; /* C=0/N=1/S=2，与DBUS拨杆编码不同。 */
    uint8_t pause, custom_left, custom_right, trigger;
    uint8_t mouse_left, mouse_right, mouse_middle;
} VideoInputOutput_t;

typedef struct
{
    uint32_t frames, crc_errors, field_errors;
    uint32_t lost_bytes, hal_errors, start_failures, stack_free_words;
} VideoInputDiag_t;

/* 调度前创建空的长度1结果队列，不启用UART或创建任务。 */
int VideoInput_InitOutput(void);
/* System静态创建；argument指向静态const BoardUartId_e，端口使用921600 8N1。 */
void VideoInput_Task(void *argument);
/* 非阻塞Peek完整副本；成功返回1，失败返回0且不改out；消费者自行判断来源年龄。 */
int VideoInput_GetOutput(VideoInputOutput_t *out);
/* 按需取得协议、端口和任务诊断，不在接收循环扫描栈。 */
void VideoInput_GetDiagnostics(VideoInputDiag_t *out);
#endif
