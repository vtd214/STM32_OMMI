// TIV BMI088 calibration — LIVE_SWD
// Sensor frame. Input acceleration m/s^2; angular velocity rad/s.
#pragma once
static const float IMU_GYRO_BIAS[3] = { 0.000021896f, -0.000041656f, -0.000918755f };
static const float IMU_ACCEL_BIAS[3] = { -0.036104286f, 0.057708733f, 0.114546950f };
static const float IMU_ACCEL_SCALE[3] = { 1.008983296f, 1.012408943f, 1.008880867f };

static inline void imu_calibrate(float a[3], float w[3]) {
  for (int i=0; i<3; ++i) {
    a[i] = (a[i] - IMU_ACCEL_BIAS[i]) * IMU_ACCEL_SCALE[i];
    w[i] = w[i] - IMU_GYRO_BIAS[i];
  }
}
