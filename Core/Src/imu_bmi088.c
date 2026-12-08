
#include "imu_bmi088.h"
#include "robot_config.h"

#include <string.h>

/*
 * BMI088 hardware interface is not configured yet.
 *
 * BMI088 contains:
 * - an accelerometer
 * - a gyroscope
 *
 * SPI/I2C transport and the actual pin mapping
 * must be confirmed before implementing register IO.
 */

volatile BMI088_Status_t bmi088_status =
    BMI088_NOT_CONFIGURED;

static BMI088_Data_t imu_data = {0};

void BMI088_Init(void)
{
    memset(&imu_data, 0, sizeof(imu_data));

    imu_data.valid = 0;

    bmi088_status = BMI088_NOT_CONFIGURED;
}

void BMI088_Task(void)
{
    /*
     * No sensor reads until bus, pins and register
     * interface have been verified.
     *
     * Keep valid = 0.
     */
}

BMI088_Status_t BMI088_GetStatus(void)
{
    return bmi088_status;
}

uint8_t BMI088_GetData(BMI088_Data_t *data)
{
    if (data == 0)
        return 0;

    *data = imu_data;

    return imu_data.valid;
}
