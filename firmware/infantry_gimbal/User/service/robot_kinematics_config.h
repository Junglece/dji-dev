/* 本车机械姿态的安装参考，不改变电机控制零位或行程。 */
#ifndef ROBOT_KINEMATICS_CONFIG_H
#define ROBOT_KINEMATICS_CONFIG_H
#define ROBOT_PITCH_HORIZONTAL_RAD 6.1959188446f /* 暂定水平参考355度。 */
#define ROBOT_PITCH_DIRECTION (-1.0f)           /* 编码器减小对应抬头。 */
/* 首版仅计算角度，各安装平移按0处理，不输出已测量空间位置。 */
#endif
