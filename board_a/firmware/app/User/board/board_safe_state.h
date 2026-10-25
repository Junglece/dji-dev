#ifndef APP_USER_BOARD_BOARD_SAFE_STATE_H
#define APP_USER_BOARD_BOARD_SAFE_STATE_H

/* 本工程会驱动外部器件的引脚，在上电与"离开 APP"前必须处于确定的安全态。
 *   现在表里只有 MPU6600 的一个片选（IMU_CS，PF6）；
 *   以后每加一个功率外设，就往这里和 .c 的 Apply() 里加一行。
 * 上电初始电平由 CubeMX 生成的 MX_GPIO_Init() 负责（它先于任何外设初始化）；
 * 本函数用于在任意时刻把电平重新拉回安全态，必须在 MX_GPIO_Init() 之后调用。 */
void Board_SafeState_Apply(void);

#endif /* APP_USER_BOARD_BOARD_SAFE_STATE_H */
