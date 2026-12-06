/* gyro DRDY唤醒的采集、融合和完整结果发布。 */
#include "bmi088.h"
#include "config_bmi088.h"
#include "transport_bmi088.h"
#include "system_timebase_1mhz.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include <string.h>

static TaskHandle_t s_task;
static StaticQueue_t s_output_control;
static uint8_t s_output_storage[sizeof(ImuOutput_t)];
static QueueHandle_t s_output_queue;
static MahonyState_t s_attitude;
/* 只保存任务实际更新的计数；芯片诊断归transport，查询时组装。 */
static struct
{
    uint32_t notifications;
    uint32_t coalesced_count;
    uint32_t output_count;
    uint32_t last_dt_us;
    uint32_t dt_rejected_count;
    uint32_t exec_us_max;
} s_diagnostics;
static volatile uint32_t s_drdy_timestamp_us;
static volatile uint32_t s_drdy_count;
static volatile uint8_t s_ready;
static uint32_t s_previous_drdy_us;
static uint8_t s_has_previous_drdy;

/* 一轮正常设备流水线：采集→融合→完成时间戳→发布，不在中途发布。 */
static void Bmi088_ProcessOnce(uint32_t drdy_us)
{
    ImuOutput_t output;
    uint32_t started_us = SystemTimebase_NowUs();
    uint32_t elapsed_us;
    uint32_t dt_us = s_has_previous_drdy ? (uint32_t)(drdy_us - s_previous_drdy_us) : 0u;
    memset(&output, 0, sizeof(output));
    if (!Bmi088Transport_ReadGyro(output.gyro_sensor_rad_s) || !Bmi088Transport_ReadAccel(output.accel_sensor_mps2) ||
        !Bmi088Transport_ReadTemperature(&output.temperature_c))
    {
        /* 读失败后阻塞一拍，避免积压的DRDY让本任务持续占用CPU。 */
        vTaskDelay(1u);
        return;
    }

    s_previous_drdy_us = drdy_us;
    s_has_previous_drdy = 1u;
    s_diagnostics.last_dt_us = dt_us;
    if (!Mahony_Update(&s_attitude, &BMI088_CONFIG.attitude, output.gyro_sensor_rad_s,
                       output.accel_sensor_mps2, BMI088_CONFIG.gyro_bias_rad_s, (float)dt_us * 1.0e-6f))
    {
        ++s_diagnostics.dt_rejected_count;
        return; /* 丢弃非法时间步，下一轮从新时刻继续。 */
    }
    memcpy(output.quaternion_wxyz, s_attitude.quaternion_wxyz, sizeof(output.quaternion_wxyz));
    memcpy(output.gyro_body_rad_s, s_attitude.gyro_body_rad_s, sizeof(output.gyro_body_rad_s));
    Quaternion_ToEuler(output.quaternion_wxyz, output.euler_rad);
    output.attitude_flags = s_attitude.flags;
    output.timestamp_us = SystemTimebase_NowUs();
    xQueueOverwrite(s_output_queue, &output);
    ++s_diagnostics.output_count;
    elapsed_us = (uint32_t)(SystemTimebase_NowUs() - started_us);
    if (elapsed_us > s_diagnostics.exec_us_max)
        s_diagnostics.exec_us_max = elapsed_us;
}

/* 持续存在的唯一 IMU 任务；无新 gyro 时阻塞，不轮询、不补跑旧数据。 */
void Bmi088_Task(void *argument)
{
    uint32_t processed_count = 0u;
    s_task = xTaskGetCurrentTaskHandle();
    Mahony_Init(&s_attitude);
    if (!Bmi088Transport_Init((const Bmi088Connection_t *)argument))
    {
        vTaskSuspend(0);
        return;
    }
    s_ready = 1u;
    for (;;)
    {
        uint32_t count, drdy_us, notifications;
        notifications = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        s_diagnostics.notifications += notifications;
        taskENTER_CRITICAL();
        count = s_drdy_count;
        drdy_us = s_drdy_timestamp_us;
        taskEXIT_CRITICAL();
        if (count == processed_count)
            continue;
        s_diagnostics.coalesced_count += (uint32_t)(count - processed_count) - 1u;
        processed_count = count;
        Bmi088_ProcessOnce(drdy_us);
    }
}

/* 调度器前创建空结果队列，不创建任务或发布伪造样本。 */
int Bmi088_InitOutput(void)
{
    if (s_output_queue != 0)
        return 0;
    s_output_queue = xQueueCreateStatic(1u, sizeof(ImuOutput_t), s_output_storage, &s_output_control);
    return s_output_queue != 0;
}

/* 仅通知已初始化任务，ISR 中不运行设备运算。 */
void Bmi088_GyroDrdyFromISR(uint32_t timestamp_us)
{
    BaseType_t wake = pdFALSE;
    if (!s_ready)
        return;
    s_drdy_timestamp_us = timestamp_us;
    ++s_drdy_count;
    vTaskNotifyGiveFromISR(s_task, &wake);
    portYIELD_FROM_ISR(wake);
}

/* 多个消费者只 Peek 各自副本，不争抢队列项。 */
int Bmi088_GetOutput(ImuOutput_t *output)
{
    if ((output == 0) || (s_output_queue == 0))
        return 0;
    return xQueuePeek(s_output_queue, output, 0u) == pdPASS;
}

/* 汇总诊断和最小剩余栈；不暴露任务句柄或队列存储。 */
void Bmi088_GetDiagnostics(Bmi088Diagnostics_t *diagnostics)
{
    Bmi088TransportDiagnostics_t driver;
    if (diagnostics == 0)
        return;
    taskENTER_CRITICAL();
    Bmi088Transport_GetDiagnostics(&driver);
    *diagnostics = (Bmi088Diagnostics_t){
        .drdy_count = s_drdy_count,
        .notifications = s_diagnostics.notifications,
        .coalesced_count = s_diagnostics.coalesced_count,
        .output_count = s_diagnostics.output_count,
        .last_dt_us = s_diagnostics.last_dt_us,
        .dt_rejected_count = s_diagnostics.dt_rejected_count,
        .exec_us_max = s_diagnostics.exec_us_max,
        .gyro_read_failures = driver.gyro_read_failures,
        .accel_read_failures = driver.accel_read_failures,
        .temperature_read_failures = driver.temperature_read_failures,
        .gyro_chip_ok = driver.gyro_chip_ok,
        .accel_chip_ok = driver.accel_chip_ok,
        .gyro_chip_id = driver.gyro_chip_id,
        .accel_chip_id = driver.accel_chip_id
    };
    taskEXIT_CRITICAL();
    diagnostics->stack_free_words = s_task ? (uint32_t)uxTaskGetStackHighWaterMark(s_task) : 0u;
}
