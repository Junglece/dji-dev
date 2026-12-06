/* 共享SPI事务和静态互斥；不解释设备寄存器。 */
#ifndef BOARD_SPI_H
#define BOARD_SPI_H

#include <stdint.h>

/* 逻辑端点；实际SPI、片选和事务预算仅在board_spi.c中定义。 */
typedef enum
{
    BOARD_SPI_IMU_GYRO = 0,
    BOARD_SPI_IMU_ACCEL = 1
} BoardSpiDevice_e;

/* main 的创建清单调用一次：创建静态互斥锁，不重复初始化 CubeMX 外设。 */
int BoardSpi_Init(void);

/* GPIO初始化后或升级前使所有片选无效；不等待，不依赖调度器或总线锁。 */
void BoardSpi_DeselectAll(void);

/* 任务上下文同步事务：锁总线 → CS低 → 收发 length 字节 → CS高 → 解锁。
 * tx/rx 由调用方提供，返回后即可复用；1 成功，0 参数/未初始化/等待或传输失败。
 * 失败时rx内容不保证有效；不从ISR调用，不解析寄存器、dummy或数据含义。 */
int BoardSpi_Transfer(BoardSpiDevice_e device, const uint8_t *tx, uint8_t *rx, uint16_t length);

#endif
