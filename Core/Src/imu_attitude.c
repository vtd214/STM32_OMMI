#include "imu_attitude.h"
#include "bmi088.h"
#include "quaternion.h"
#include "imu_calibration.h"

/* 0: measured offline bias (validation build). 1: original startup bias. */
#ifndef TIV_USE_STARTUP_GYRO_BIAS
#define TIV_USE_STARTUP_GYRO_BIAS 1
#endif
#if TIV_USE_STARTUP_GYRO_BIAS != 0 && TIV_USE_STARTUP_GYRO_BIAS != 1
#error Invalid gyro bias policy
#endif

#include <math.h>
#include <stddef.h>

static quaternion imu_q = { .s = 1.0f };
static volatile float imu_yaw_deg = 0.0f;

static uint32_t latest_gyro_timestamp_ms;
static float latest_gyro_z_rad_s;
static uint8_t latest_gyro_valid;
/* Sum of every calibrated 100 Hz gyro_z sample since the last RS485 0x04
 * frame, so the frame carries the window mean instead of one sample (the
 * single 1-in-4 sample aliased the stick-slip spin and under-read yaw ~11%). */
static float gyro_z_window_sum;
static uint32_t gyro_z_window_count;
static IMU_CalibratedSample_t latest_calibrated;

uint8_t IMU_GetLatestCalibrated(IMU_CalibratedSample_t *out)
{
    if (latest_gyro_valid == 0U || out == NULL) return 0U;
    *out = latest_calibrated;
    return 1U;
}

uint8_t IMU_GetLatestGyroZ(uint32_t *timestamp_ms, float *gyro_z_rad_s)
{
    if (latest_gyro_valid == 0U ||
        timestamp_ms == NULL ||
        gyro_z_rad_s == NULL)
    {
        return 0U;
    }

    *timestamp_ms = latest_gyro_timestamp_ms;
    *gyro_z_rad_s = latest_gyro_z_rad_s;
    return 1U;
}

uint8_t IMU_TakeGyroZMean(float *gyro_z_mean_rad_s)
{
    if (latest_gyro_valid == 0U ||
        gyro_z_mean_rad_s == NULL ||
        gyro_z_window_count == 0U)
    {
        return 0U;
    }

    *gyro_z_mean_rad_s = gyro_z_window_sum / (float)gyro_z_window_count;
    gyro_z_window_sum = 0.0f;
    gyro_z_window_count = 0U;
    return 1U;
}

void IMU_AttitudeTask(void)
{
    static uint32_t last_poll_ms;
    static uint32_t last_sample_ms;
    static uint8_t have_previous_sample;

    /* Đợi bài đo bias lúc khởi động hoàn tất. */
    if (imu_diag.completed == 0U ||
        imu_diag.success == 0U ||
        imu_diag.errors != 0U)
    {
        latest_gyro_valid = 0U;
        have_previous_sample = 0U;
        gyro_z_window_sum = 0.0f;
        gyro_z_window_count = 0U;
        return;
    }

    const uint32_t now = HAL_GetTick();
    if (now - last_poll_ms < 10U)
    {
        return;
    }
    last_poll_ms = now;

    BMI088_RawData_t sample;
    if (BMI088_ReadData(&sample) != HAL_OK)
    {
        latest_gyro_valid = 0U;
        have_previous_sample = 0U;
        gyro_z_window_sum = 0.0f;
        gyro_z_window_count = 0U;
        return;
    }

    /* Raw driver/mailbox/diagnostics stay unchanged. Correct only the consumer sample. */
    float a[3] = {sample.ax, sample.ay, sample.az};
    float w[3] = {sample.gx, sample.gy, sample.gz};
    imu_calibrate(a, w);
#if TIV_USE_STARTUP_GYRO_BIAS
    /* Select startup bias INSTEAD of offline bias; never subtract both. */
    w[0] = sample.gx - imu_diag.mean[3];
    w[1] = sample.gy - imu_diag.mean[4];
    w[2] = sample.gz - imu_diag.mean[5];
#endif
    const float gyro_x = w[0];
    const float gyro_y = w[1];
    const float gyro_z = w[2];

    latest_calibrated = (IMU_CalibratedSample_t){
        .timestamp_ms = sample.timestamp_ms,
        .accel_m_s2 = {a[0], a[1], a[2]},
        .gyro_rad_s = {w[0], w[1], w[2]}
    };

    /* Dùng cùng mẫu cho telemetry RS485 và quaternion. */
    latest_gyro_timestamp_ms = sample.timestamp_ms;
    latest_gyro_z_rad_s = gyro_z;
    latest_gyro_valid = 1U;
    gyro_z_window_sum += gyro_z;
    gyro_z_window_count++;

    if (have_previous_sample == 0U)
    {
        last_sample_ms = sample.timestamp_ms;
        have_previous_sample = 1U;
        return;
    }

    const uint32_t dt_ms = sample.timestamp_ms - last_sample_ms;
    last_sample_ms = sample.timestamp_ms;

    if (dt_ms == 0U || dt_ms > 50U)
    {
        return;
    }

    const float half_dt = 0.0005f * (float)dt_ms;
    const quaternion dq = {
        .s = 1.0f,
        .i = gyro_x * half_dt,
        .j = gyro_y * half_dt,
        .k = gyro_z * half_dt
    };

    quaternion next;
    quat_mult(&next, imu_q, dq);
    quat_norm(&next);
    imu_q = next;

    const float yaw_rad = atan2f(
        2.0f * (imu_q.s * imu_q.k + imu_q.i * imu_q.j),
        1.0f - 2.0f * (imu_q.j * imu_q.j + imu_q.k * imu_q.k)
    );

    imu_yaw_deg = yaw_rad * 57.2957795f;
}
