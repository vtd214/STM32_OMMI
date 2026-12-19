#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H


#include <stdint.h>

/* Sensor frame, SI units. Consumer API; call from the main loop only.
 * Timestamp allows the caller to check freshness. */
typedef struct {
    uint32_t timestamp_ms;
    float accel_m_s2[3];
    float gyro_rad_s[3];
} IMU_CalibratedSample_t;

uint8_t IMU_GetLatestCalibrated(IMU_CalibratedSample_t *out);
void IMU_AttitudeTask(void);
uint8_t IMU_GetLatestGyroZ(uint32_t *timestamp_ms, float *gyro_z_rad_s);
/* Mean of all gyro_z samples since the previous call; resets the window. */
uint8_t IMU_TakeGyroZMean(float *gyro_z_mean_rad_s);

#endif
