#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H


#include <stdint.h>

void IMU_AttitudeTask(void);
uint8_t IMU_GetLatestGyroZ(uint32_t *timestamp_ms, float *gyro_z_rad_s);

#endif
