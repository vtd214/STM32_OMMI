
#ifndef BMI088_H
#define BMI088_H

#include "main.h"
#include "spi.h"
#include <stdint.h>

/* ============ CHIP ID ============ */
#define BMI088_ACC_CHIP_ID_REG   0x00U
#define BMI088_GYRO_CHIP_ID_REG  0x00U

#define BMI088_ACC_CHIP_ID      0x1EU
#define BMI088_GYRO_CHIP_ID     0x0FU

/* ============ ACC REGISTERS ============ */
#define BMI088_ACC_DATA_REG      0x12U
#define BMI088_ACC_CONF_REG      0x40U
#define BMI088_ACC_RANGE_REG     0x41U
#define BMI088_ACC_PWR_CONF_REG  0x7CU
#define BMI088_ACC_PWR_CTRL_REG  0x7DU

/* ============ GYRO REGISTERS ============ */
#define BMI088_GYRO_DATA_REG     0x02U
#define BMI088_GYRO_RANGE_REG    0x0FU
#define BMI088_GYRO_BW_REG       0x10U
#define BMI088_GYRO_LPM1_REG     0x11U

/* ============ CONFIGURATION ============ */
#define BMI088_ACC_CONF_100HZ    0xA8U
#define BMI088_ACC_RANGE_3G      0x00U

#define BMI088_GYRO_RANGE_250    0x03U
#define BMI088_GYRO_BW_100HZ     0x07U

#define BMI088_GRAVITY           9.80665f
#define BMI088_DEG_TO_RAD        0.01745329252f

/* ============ DIAGNOSTIC ============ */
#define BMI088_SAMPLE_PERIOD_MS  10U
#define BMI088_TARGET_SAMPLES    3000U
#define BMI088_TEST_TIMEOUT_MS   35000U

/* ============ CHIP ID RESULT ============ */
typedef struct
{
    uint8_t acc_id;
    uint8_t gyro_id;

    HAL_StatusTypeDef acc_status;
    HAL_StatusTypeDef gyro_status;

} BMI088_ID_Result_t;

/*
 * Distinct name avoids collision with
 * legacy imu_bmi088.h BMI088_Data_t.
 */
typedef struct
{
    int16_t ax_raw;
    int16_t ay_raw;
    int16_t az_raw;

    int16_t gx_raw;
    int16_t gy_raw;
    int16_t gz_raw;

    float ax;
    float ay;
    float az;

    float gx;
    float gy;
    float gz;

    uint32_t timestamp_ms;

} BMI088_RawData_t;

/*
 * Diagnostic array order:
 * 0 = ax
 * 1 = ay
 * 2 = az
 * 3 = gx
 * 4 = gy
 * 5 = gz
 */
typedef struct
{
    uint32_t samples;
    uint32_t errors;

    uint32_t start_ms;
    uint32_t elapsed_ms;

    uint32_t max_period_ms;
    uint32_t max_read_ms;

    uint8_t enabled;
    uint8_t completed;
    uint8_t success;

    float mean[6];
    float stddev[6];

} BMI088_Diag_t;

/* Debug-accessible diagnostic results */
extern BMI088_Diag_t imu_diag;

/* Chip identification */
BMI088_ID_Result_t BMI088_CheckID(void);

/* Hardware driver */
HAL_StatusTypeDef BMI088_HW_Init(void);

HAL_StatusTypeDef BMI088_ReadData(
    BMI088_RawData_t *data);

/* 100Hz diagnostic */
void BMI088_DiagStart(void);
void BMI088_HW_Task(void);

#endif
