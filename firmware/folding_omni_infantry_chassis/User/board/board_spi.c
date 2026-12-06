/* 共享SPI事务和静态互斥；不解释设备寄存器。 */
#include "board_spi.h"
#include "main.h"
#include "spi.h"
#include "FreeRTOS.h"
#include "semphr.h"

/* 只有已生成且实际使用的总线占用对象；增加 SPI 通道时扩展这张硬件表。 */
typedef struct
{
    SPI_HandleTypeDef *handle;
    StaticSemaphore_t mutex_storage;
    SemaphoreHandle_t mutex;
} BoardSpiBus_t;

static BoardSpiBus_t s_buses[] = {{.handle = &hspi1}};

/* 表索引对应逻辑端点；两个片选共享同一总线锁和20ms事务总预算。 */
static const struct
{
    BoardSpiBus_t *bus;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint32_t timeout_ms;
} s_devices[] = {
    {&s_buses[0], IMU_GYRO_CS_GPIO_Port, IMU_GYRO_CS_Pin, 20u},
    {&s_buses[0], IMU_ACCEL_CS_GPIO_Port, IMU_ACCEL_CS_Pin, 20u}
};

/* 通过同一端点表恢复空闲片选；也可在互斥对象创建前调用。 */
void BoardSpi_DeselectAll(void)
{
    uint32_t i;
    for (i = 0u; i < sizeof(s_devices) / sizeof(s_devices[0]); ++i)
        HAL_GPIO_WritePin(s_devices[i].cs_port, s_devices[i].cs_pin, GPIO_PIN_SET);
}

/* 在调度器启动前创建静态对象；SPI 寄存器仍由 CubeMX 初始化。 */
int BoardSpi_Init(void)
{
    uint32_t i;
    for (i = 0u; i < sizeof(s_buses) / sizeof(s_buses[0]); ++i)
    {
        if (s_buses[i].mutex != 0)
            return 0;
        s_buses[i].mutex = xSemaphoreCreateMutexStatic(&s_buses[i].mutex_storage);
    }
    return 1;
}

/* 把片选和传输放入同一个总线互斥范围；任何传输结果都释放片选与锁。 */
int BoardSpi_Transfer(BoardSpiDevice_e device, const uint8_t *tx, uint8_t *rx, uint16_t length)
{
    BoardSpiBus_t *bus;
    TickType_t wait_ticks;
    uint32_t started_ms, elapsed_ms;
    HAL_StatusTypeDef status;

    if ((uint32_t)device >= sizeof(s_devices) / sizeof(s_devices[0]) || tx == 0 || rx == 0 || length == 0u)
        return 0;
    bus = s_devices[device].bus;
    if (bus->mutex == 0)
        return 0;

    wait_ticks = pdMS_TO_TICKS(s_devices[device].timeout_ms);
    if (wait_ticks == 0u)
        wait_ticks = 1u;
    started_ms = HAL_GetTick();
    if (xSemaphoreTake(bus->mutex, wait_ticks) != pdTRUE)
        return 0;

    elapsed_ms = (uint32_t)(HAL_GetTick() - started_ms);
    if (elapsed_ms >= s_devices[device].timeout_ms)
    {
        (void)xSemaphoreGive(bus->mutex);
        return 0;
    }

    HAL_GPIO_WritePin(s_devices[device].cs_port, s_devices[device].cs_pin, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(bus->handle, (uint8_t *)tx, rx, length,
                                    s_devices[device].timeout_ms - elapsed_ms);
    HAL_GPIO_WritePin(s_devices[device].cs_port, s_devices[device].cs_pin, GPIO_PIN_SET);
    (void)xSemaphoreGive(bus->mutex);
    return status == HAL_OK;
}
