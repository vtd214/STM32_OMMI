
#ifndef IMU_BMI088_H
#define IMU_BMI088_H

#include <stdint.h>

typedef enum
{
    BMI088_NOT_CONFIGURED = 0,
    BMI088_OK,
    BMI088_ERROR
} BMI088_Status_t;

typedef struct
{
    float ax;
    float ay;
    float az;

    float gx;
    float gy;
    float gz;

    uint32_t timestamp_ms;
    uint8_t valid;

} BMI088_Data_t;

extern volatile BMI088_Status_t bmi088_status;

void BMI088_Init(void);
void BMI088_Task(void);

BMI088_Status_t BMI088_GetStatus(void);
uint8_t BMI088_GetData(BMI088_Data_t *data);

#endif
