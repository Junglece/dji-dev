/* 专用测试消息的解析、应答与只读状态编码。 */
#ifndef HOST_MOTOR_TEST_H
#define HOST_MOTOR_TEST_H
#include "frame.h"
#define MOTOR_TEST_MSG_COMMAND 0x52u
#define MOTOR_TEST_MSG_STATE   0x53u
#define MOTOR_TEST_MSG_CONFIG  0x54u
#define MOTOR_TEST_MSG_RAW_CAN 0x55u
#define MOTOR_TEST_SIGNATURE   0x3153544Du /* 线字节MTS1，识别专用APP。 */
/* Host RX借用帧现场解码；运动请求复制给下一控制拍，绝不保存payload指针。 */
void HostMotorTest_Request(const ProtoFrame_t *frame);
/* 控制拍开始应用最多一条完整请求，再非阻塞应答；无新任务或额外队列。 */
void HostMotorTest_ApplyPending(int output_enabled);
#endif
