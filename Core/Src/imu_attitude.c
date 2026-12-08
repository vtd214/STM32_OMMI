#include "imu_attitude.h"
#include "bmi088.h"
#include "quaternion.h"

#include <math.h>
#include <stddef.h>

static quaternion imu_q = { .s = 1.0f };
static volatile float imu_yaw_deg = 0.0f;

static uint32_t latest_gyro_timestamp_ms;
static float latest_gyro_z_rad_s;
static uint8_t latest_gyro_valid;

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
        return;
    }

    /* BMI088_ReadData() đã trả tốc độ góc theo rad/s. */
    const float gyro_x = sample.gx - imu_diag.mean[3];
    const float gyro_y = sample.gy - imu_diag.mean[4];
    const float gyro_z = sample.gz - imu_diag.mean[5];

    /* Dùng cùng mẫu cho telemetry RS485 và quaternion. */
    latest_gyro_timestamp_ms = sample.timestamp_ms;
    latest_gyro_z_rad_s = gyro_z;
    latest_gyro_valid = 1U;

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
