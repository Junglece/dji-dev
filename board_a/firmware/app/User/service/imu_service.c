#include "imu_service.h"

#include <math.h>
#include <string.h>

#include "mpu6600.h"
#include "imu_calibration.h"
#include "imu_config.h"
#include "timebase.h"

#include "FreeRTOS.h"
#include "task.h"

#define IMU_SERVICE_TASK_STACK_WORDS 512u
#define IMU_SERVICE_TASK_PRIORITY    (tskIDLE_PRIORITY + 5u)
#define IMU_SERVICE_TEMP_DIVIDER     64u
#define IMU_SERVICE_EXEC_RING        128u

static StaticTask_t s_task_control;
static StackType_t  s_task_stack[IMU_SERVICE_TASK_STACK_WORDS];
static TaskHandle_t s_task;

static volatile uint32_t s_gyro_drdy_timestamp_us;
static volatile uint32_t s_acc_drdy_timestamp_us;
static volatile uint32_t s_gyro_pending;
static volatile uint32_t s_acc_pending;
static volatile ImuServiceDiag_t s_diag;
static volatile uint32_t s_calibration_request;

static ImuSampleData_t       s_published;
static ImuCalibrationConfig_t s_active_calibration;
static uint8_t                s_calibration_ok;
static uint32_t               s_previous_gyro_timestamp_us;
static uint32_t               s_previous_acc_timestamp_us;
static float                  s_bias_sum_body[3];
static uint32_t               s_bias_count;

static uint16_t s_gyro_exec_ring[IMU_SERVICE_EXEC_RING];
static uint16_t s_accel_exec_ring[IMU_SERVICE_EXEC_RING];
static uint32_t s_gyro_exec_written;
static uint32_t s_accel_exec_written;

static float ImuService_VectorNorm(const float vector[3])
{
    return sqrtf(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
}

static void ImuService_CopyActiveBias(void)
{
    uint8_t axis;

    for (axis = 0u; axis < 3u; ++axis)
    {
        s_published.gyro_bias_rad_s[axis] = s_active_calibration.gyro_bias_body_rad_s[axis];
    }
}

static void ImuService_StartCalibration(void)
{
    (void)memset(s_bias_sum_body, 0, sizeof(s_bias_sum_body));
    s_bias_count = 0u;
    s_diag.bias_samples = 0u;
    s_published.calibration_state = (uint8_t)IMU_CALIBRATION_COLLECTING;
    s_diag.calibration_state = (uint8_t)IMU_CALIBRATION_COLLECTING;
}

static void ImuService_RejectCalibration(void)
{
    s_bias_count = 0u;
    s_diag.bias_samples = 0u;
    s_diag.calibration_rejections += 1u;
    s_published.calibration_state = (uint8_t)IMU_CALIBRATION_REJECTED;
    s_diag.calibration_state = (uint8_t)IMU_CALIBRATION_REJECTED;
}

static void ImuService_CollectCalibration(const float raw_body_rad_s[3], uint32_t gyro_timestamp_us)
{
    float corrected[3];
    float gyro_norm;
    float accel_norm;
    uint32_t accel_age_us;
    uint8_t axis;

    if (s_published.calibration_state != (uint8_t)IMU_CALIBRATION_COLLECTING)
    {
        return;
    }
    if (s_published.acc_valid == 0u)
    {
        return;
    }

    accel_age_us = Timebase_ElapsedUs(s_published.acc_timestamp_us, gyro_timestamp_us);
    if (accel_age_us > IMU_CALIBRATION_ACCEL_MAX_AGE_US)
    {
        return;
    }
    for (axis = 0u; axis < 3u; ++axis)
    {
        corrected[axis] = raw_body_rad_s[axis] - s_active_calibration.gyro_bias_body_rad_s[axis];
    }
    gyro_norm = ImuService_VectorNorm(corrected);
    accel_norm = ImuService_VectorNorm(s_published.acc_mps2);
    if ((gyro_norm > IMU_CALIBRATION_GYRO_LIMIT_RAD_S) ||
        (fabsf(accel_norm - IMU_CALIBRATION_GRAVITY_MPS2) >
         IMU_CALIBRATION_ACCEL_TOLERANCE_MPS2))
    {
        ImuService_RejectCalibration();
        return;
    }

    for (axis = 0u; axis < 3u; ++axis)
    {
        s_bias_sum_body[axis] += raw_body_rad_s[axis];
    }
    s_bias_count += 1u;
    s_diag.bias_samples = s_bias_count;

    if (s_bias_count >= IMU_CALIBRATION_SAMPLE_COUNT)
    {
        for (axis = 0u; axis < 3u; ++axis)
        {
            s_active_calibration.gyro_bias_body_rad_s[axis] =
                s_bias_sum_body[axis] / (float)s_bias_count;
        }
        ImuService_CopyActiveBias();
        s_published.calibration_state = (uint8_t)IMU_CALIBRATION_RAM;
        s_diag.calibration_state = (uint8_t)IMU_CALIBRATION_RAM;
        s_diag.recalibrations += 1u;
    }
}

static uint32_t ImuService_ValidMask(void)
{
    uint32_t mask = 0u;

    if (s_diag.sample_count != 0u)
    {
        mask |= IMU_SAMPLE_VALID_GYRO;
    }
    if (s_published.calibrated != 0u)
    {
        mask |= IMU_SAMPLE_VALID_GYRO_BIAS;
    }
    if (s_published.acc_valid != 0u)
    {
        mask |= IMU_SAMPLE_VALID_ACCEL;
    }
    if (s_published.temperature_valid != 0u)
    {
        mask |= IMU_SAMPLE_VALID_TEMPERATURE;
    }
    return mask;
}

/* 采样函数只更新 s_published，不发布：一颗 MPU6600 用一个中断同时点亮陀螺和加计两条
 * 路径，一次突发只允许发布一次，见 ImuService_Run。返回 1 表示本拍更新了本路字段。 */
static uint8_t ImuService_SampleGyroInner(void)
{
    int16_t raw[3];
    float sensor_rad_s[3];
    float raw_body_rad_s[3];
    uint32_t timestamp_us = s_gyro_drdy_timestamp_us;

    if (Mpu6600_ReadGyroRaw(raw) == 0)
    {
        s_diag.read_failures += 1u;
        return 0u;
    }
    if (s_calibration_ok == 0u)
    {
        return 0u;
    }

    Mpu6600_GyroRawToChipRadS(raw, sensor_rad_s);
    ImuCalibration_MapSensorToBody(&s_active_calibration, sensor_rad_s, raw_body_rad_s);

    if (s_calibration_request != 0u)
    {
        s_calibration_request = 0u;
        ImuService_StartCalibration();
    }
    ImuService_CollectCalibration(raw_body_rad_s, timestamp_us);
    ImuCalibration_ApplyGyro(&s_active_calibration, sensor_rad_s, s_published.gyro_rad_s);
    ImuService_CopyActiveBias();

    s_published.sample_timestamp_us = timestamp_us;
    s_published.sample_interval_us = (s_previous_gyro_timestamp_us == 0u)
        ? 0u
        : Timebase_ElapsedUs(s_previous_gyro_timestamp_us, timestamp_us);
    s_previous_gyro_timestamp_us = timestamp_us;

    s_diag.sample_count += 1u;
    return 1u;
}

static uint8_t ImuService_SampleAccelInner(void)
{
    int16_t raw[3];
    float sensor_mps2[3];
    float temperature_c;
    uint32_t timestamp_us = s_acc_drdy_timestamp_us;

    if (Mpu6600_ReadAccelRaw(raw) == 0)
    {
        s_diag.acc_read_failures += 1u;
        return 0u;
    }
    if (s_calibration_ok == 0u)
    {
        return 0u;
    }

    Mpu6600_AccelRawToChipMps2(raw, sensor_mps2);
    ImuCalibration_ApplyAccel(&s_active_calibration, sensor_mps2, s_published.acc_mps2);
    s_published.acc_timestamp_us = timestamp_us;
    s_published.acc_interval_us = (s_previous_acc_timestamp_us == 0u)
        ? 0u
        : Timebase_ElapsedUs(s_previous_acc_timestamp_us, timestamp_us);
    s_previous_acc_timestamp_us = timestamp_us;
    s_published.acc_valid = 1u;
    s_diag.acc_sample_count += 1u;

    if ((s_diag.acc_sample_count % IMU_SERVICE_TEMP_DIVIDER) == 0u)
    {
        if (Mpu6600_ReadTemperature(&temperature_c) != 0)
        {
            s_published.temperature_c = temperature_c;
            s_published.temperature_valid = 1u;
            s_diag.temperature_samples += 1u;
        }
        else
        {
            s_diag.temperature_read_failures += 1u;
        }
    }

    return 1u;
}

static uint8_t ImuService_MeasureGyro(void)
{
    uint32_t start_us = Timebase_NowUs();
    uint32_t elapsed_us;
    uint8_t updated;

    updated = ImuService_SampleGyroInner();
    elapsed_us = Timebase_ElapsedUs(start_us, Timebase_NowUs());
    if (elapsed_us > s_diag.gyro_exec_us_max)
    {
        s_diag.gyro_exec_us_max = elapsed_us;
    }
    s_gyro_exec_ring[s_gyro_exec_written % IMU_SERVICE_EXEC_RING] = (uint16_t)elapsed_us;
    s_gyro_exec_written += 1u;
    s_diag.exec_sample_count += 1u;
    return updated;
}

static uint8_t ImuService_MeasureAccel(void)
{
    uint32_t start_us = Timebase_NowUs();
    uint32_t elapsed_us;
    uint8_t updated;

    updated = ImuService_SampleAccelInner();
    elapsed_us = Timebase_ElapsedUs(start_us, Timebase_NowUs());
    if (elapsed_us > s_diag.accel_exec_us_max)
    {
        s_diag.accel_exec_us_max = elapsed_us;
    }
    s_accel_exec_ring[s_accel_exec_written % IMU_SERVICE_EXEC_RING] = (uint16_t)elapsed_us;
    s_accel_exec_written += 1u;
    s_diag.exec_sample_count += 1u;
    return updated;
}

static void ImuService_Run(void)
{
    for (;;)
    {
        uint32_t notifications = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint8_t sampled = 0u;

        if (notifications == 0u)
        {
            continue;
        }
        s_diag.notifications += notifications;

        if (s_gyro_pending != 0u)
        {
            s_gyro_pending = 0u;
            sampled |= ImuService_MeasureGyro();
        }
        if (s_acc_pending != 0u)
        {
            s_acc_pending = 0u;
            sampled |= ImuService_MeasureAccel();
        }

        /* 一次突发只发布一次：陀螺和加计的时间戳来自同一个 DRDY，分两次发布会让
         * 消费者读到"陀螺已更新、加计还没更新"的那一拍（上板表现为 A9 偶发相差
         * 正好一个采样周期 1000 µs）。两条路都没采样成功时不发布。 */
        if (sampled != 0u)
        {
            ImuSampleBB_Publish(&s_published, ImuService_ValidMask());
        }
    }
}

static void ImuServiceTask(void *argument)
{
    (void)argument;
    s_task = xTaskGetCurrentTaskHandle();

    /* A 板是一颗 MPU6600 同时供陀螺和加计，所以只初始化一次；两个诊断位同值。
     * 保留两个字段是因为上位机 108 字节快照里有它们——线格式不动。 */
    s_diag.chip_ok = (uint8_t)((Mpu6600_Init() != 0) ? 1u : 0u);
    s_diag.accel_chip_ok = s_diag.chip_ok;
    (void)memset(&s_published, 0, sizeof(s_published));

    s_active_calibration = g_imu_calibration_source;
    s_calibration_ok = (uint8_t)((ImuCalibration_Validate(&s_active_calibration) != 0) ? 1u : 0u);
    if (s_calibration_ok != 0u)
    {
        s_published.calibrated = 1u;
        s_published.calibration_state = (uint8_t)IMU_CALIBRATION_SOURCE;
        s_diag.calibrated = 1u;
        s_diag.calibration_state = (uint8_t)IMU_CALIBRATION_SOURCE;
        ImuService_CopyActiveBias();
    }
    else
    {
        s_diag.source_config_invalid = 1u;
    }

    ImuSampleBB_Publish(&s_published, ImuService_ValidMask());
    ImuService_Run();
}

int ImuService_CreateTask(void)
{
    if (s_task != 0)
    {
        return 0;
    }

    (void)memset((void *)&s_diag, 0, sizeof(s_diag));
    s_task = xTaskCreateStatic(ImuServiceTask,
                               "ImuSample",
                               IMU_SERVICE_TASK_STACK_WORDS,
                               0,
                               IMU_SERVICE_TASK_PRIORITY,
                               s_task_stack,
                               &s_task_control);
    return (s_task != 0) ? 1 : 0;
}

void ImuService_DataReadyFromISR(uint32_t timestamp_us)
{
    BaseType_t woken = pdFALSE;

    /* A 板 MPU6600 只有一个数据就绪脚（PB8 -> EXTI9_5），而陀螺和加计是同一次 14 字节
     * 突发读回来的，所以一个中断同时点亮两条采样路径，并给它们同一个时刻。 */
    s_gyro_drdy_timestamp_us = timestamp_us;
    s_acc_drdy_timestamp_us = timestamp_us;
    s_diag.drdy_isr_count += 1u;
    s_diag.acc_drdy_isr_count += 1u;
    if (s_gyro_pending != 0u)
    {
        s_diag.missed_count += 1u;
    }
    if (s_acc_pending != 0u)
    {
        s_diag.acc_missed_count += 1u;
    }
    s_gyro_pending = 1u;
    s_acc_pending = 1u;
    if (s_task != 0)
    {
        (void)vTaskNotifyGiveFromISR(s_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void ImuService_RequestCalibration(void)
{
    if (s_calibration_ok != 0u)
    {
        s_calibration_request = 1u;
    }
}

static uint16_t ImuService_Percentile(const uint16_t *ring, uint32_t written, uint32_t percent)
{
    uint16_t sorted[IMU_SERVICE_EXEC_RING];
    uint32_t count = (written < IMU_SERVICE_EXEC_RING) ? written : IMU_SERVICE_EXEC_RING;
    uint32_t base;
    uint32_t i;
    uint32_t j;

    if (count == 0u)
    {
        return 0u;
    }
    (void)memcpy(sorted, ring, sizeof(sorted));
    for (i = 1u; i < IMU_SERVICE_EXEC_RING; ++i)
    {
        uint16_t key = sorted[i];

        j = i;
        while ((j > 0u) && (sorted[j - 1u] > key))
        {
            sorted[j] = sorted[j - 1u];
            j--;
        }
        sorted[j] = key;
    }
    base = IMU_SERVICE_EXEC_RING - count;
    i = base + ((count * percent) / 100u);
    if (i >= IMU_SERVICE_EXEC_RING)
    {
        i = IMU_SERVICE_EXEC_RING - 1u;
    }
    return sorted[i];
}

void ImuService_GetDiagnostics(ImuServiceDiag_t *out)
{
    if (out != 0)
    {
        taskENTER_CRITICAL();
        (void)memcpy(out, (const void *)&s_diag, sizeof(*out));
        taskEXIT_CRITICAL();

        out->gyro_exec_us_p50 = ImuService_Percentile(s_gyro_exec_ring, s_gyro_exec_written, 50u);
        out->gyro_exec_us_p95 = ImuService_Percentile(s_gyro_exec_ring, s_gyro_exec_written, 95u);
        out->accel_exec_us_p50 = ImuService_Percentile(s_accel_exec_ring, s_accel_exec_written, 50u);
        out->accel_exec_us_p95 = ImuService_Percentile(s_accel_exec_ring, s_accel_exec_written, 95u);
    }
}

uint32_t ImuService_GetStackFreeWords(void)
{
    if (s_task == 0)
    {
        return 0u;
    }
    return (uint32_t)uxTaskGetStackHighWaterMark(s_task);
}
