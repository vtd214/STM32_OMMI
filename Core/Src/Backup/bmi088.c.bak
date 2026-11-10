
#include "bmi088.h"
#include <math.h>
#include <string.h>

/* ============================================
 * BMI088 HARDWARE DRIVER
 * STM32F401CCU6 - SPI1
 *
 * PA4 = ACC CS
 * PB0 = GYRO CS
 * PA5 = SCK
 * PA6 = MISO
 * PA7 = MOSI
 *
 * SPI Mode 0, 500 kHz
 * ============================================ */

#define BMI088_SPI_TIMEOUT_MS 20U

/* ============================================
 * PRIVATE STATE
 * ============================================ */

BMI088_Diag_t imu_diag = {0};

static float diag_m2[6] = {0};

static uint32_t next_sample_ms = 0;
static uint32_t last_sample_ms = 0;

/* ============================================
 * CHIP SELECT
 * ============================================ */

static void BMI088_DeselectAll(void)
{
    HAL_GPIO_WritePin(
        IMU_CS1_GPIO_Port,
        IMU_CS1_Pin,
        GPIO_PIN_SET);

    HAL_GPIO_WritePin(
        IMU_CS2_GPIO_Port,
        IMU_CS2_Pin,
        GPIO_PIN_SET);
}

/* ============================================
 * SPI ACCELEROMETER READ
 *
 * Byte 0: register address
 * Byte 1: dummy
 * Byte 2+: data
 * ============================================ */

static HAL_StatusTypeDef Acc_Read(
    uint8_t reg,
    uint8_t *buf,
    uint8_t len)
{
    uint8_t tx[8] = {0};
    uint8_t rx[8] = {0};

    if (buf == NULL || len == 0U || len > 6U)
        return HAL_ERROR;

    tx[0] = (uint8_t)(reg | 0x80U);

    BMI088_DeselectAll();

    HAL_GPIO_WritePin(
        IMU_CS1_GPIO_Port,
        IMU_CS1_Pin,
        GPIO_PIN_RESET);

    HAL_StatusTypeDef status =
        HAL_SPI_TransmitReceive(
            &hspi1,
            tx,
            rx,
            (uint16_t)(len + 2U),
            BMI088_SPI_TIMEOUT_MS);

    HAL_GPIO_WritePin(
        IMU_CS1_GPIO_Port,
        IMU_CS1_Pin,
        GPIO_PIN_SET);

    if (status == HAL_OK)
    {
        memcpy(buf, &rx[2], len);
    }

    return status;
}

/* ============================================
 * SPI GYROSCOPE READ
 *
 * Byte 0: register address
 * Byte 1+: data
 * ============================================ */

static HAL_StatusTypeDef Gyro_Read(
    uint8_t reg,
    uint8_t *buf,
    uint8_t len)
{
    uint8_t tx[7] = {0};
    uint8_t rx[7] = {0};

    if (buf == NULL || len == 0U || len > 6U)
        return HAL_ERROR;

    tx[0] = (uint8_t)(reg | 0x80U);

    BMI088_DeselectAll();

    HAL_GPIO_WritePin(
        IMU_CS2_GPIO_Port,
        IMU_CS2_Pin,
        GPIO_PIN_RESET);

    HAL_StatusTypeDef status =
        HAL_SPI_TransmitReceive(
            &hspi1,
            tx,
            rx,
            (uint16_t)(len + 1U),
            BMI088_SPI_TIMEOUT_MS);

    HAL_GPIO_WritePin(
        IMU_CS2_GPIO_Port,
        IMU_CS2_Pin,
        GPIO_PIN_SET);

    if (status == HAL_OK)
    {
        memcpy(buf, &rx[1], len);
    }

    return status;
}

/* ============================================
 * SPI WRITE FUNCTIONS
 * ============================================ */

static HAL_StatusTypeDef Acc_Write(
    uint8_t reg,
    uint8_t value)
{
    uint8_t tx[2] =
    {
        (uint8_t)(reg & 0x7FU),
        value
    };

    BMI088_DeselectAll();

    HAL_GPIO_WritePin(
        IMU_CS1_GPIO_Port,
        IMU_CS1_Pin,
        GPIO_PIN_RESET);

    HAL_StatusTypeDef status =
        HAL_SPI_Transmit(
            &hspi1,
            tx,
            2U,
            BMI088_SPI_TIMEOUT_MS);

    HAL_GPIO_WritePin(
        IMU_CS1_GPIO_Port,
        IMU_CS1_Pin,
        GPIO_PIN_SET);

    return status;
}

static HAL_StatusTypeDef Gyro_Write(
    uint8_t reg,
    uint8_t value)
{
    uint8_t tx[2] =
    {
        (uint8_t)(reg & 0x7FU),
        value
    };

    BMI088_DeselectAll();

    HAL_GPIO_WritePin(
        IMU_CS2_GPIO_Port,
        IMU_CS2_Pin,
        GPIO_PIN_RESET);

    HAL_StatusTypeDef status =
        HAL_SPI_Transmit(
            &hspi1,
            tx,
            2U,
            BMI088_SPI_TIMEOUT_MS);

    HAL_GPIO_WritePin(
        IMU_CS2_GPIO_Port,
        IMU_CS2_Pin,
        GPIO_PIN_SET);

    return status;
}

/* ============================================
 * VERIFY REGISTER WRITES
 * ============================================ */

static HAL_StatusTypeDef Acc_WriteVerify(
    uint8_t reg,
    uint8_t value)
{
    uint8_t actual = 0;

    if (Acc_Write(reg, value) != HAL_OK)
        return HAL_ERROR;

    HAL_Delay(2);

    if (Acc_Read(reg, &actual, 1U) != HAL_OK)
        return HAL_ERROR;

    return (actual == value)
           ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef Gyro_WriteVerify(
    uint8_t reg,
    uint8_t value,
    uint8_t mask)
{
    uint8_t actual = 0;

    if (Gyro_Write(reg, value) != HAL_OK)
        return HAL_ERROR;

    HAL_Delay(2);

    if (Gyro_Read(reg, &actual, 1U) != HAL_OK)
        return HAL_ERROR;

    return ((actual & mask) == (value & mask))
           ? HAL_OK : HAL_ERROR;
}

/* ============================================
 * CHIP ID CHECK
 * ============================================ */

BMI088_ID_Result_t BMI088_CheckID(void)
{
    BMI088_ID_Result_t result = {0};

    uint8_t dummy = 0;

    BMI088_DeselectAll();

    HAL_Delay(10);

    /*
     * First ACC transaction selects SPI mode.
     * Ignore the returned byte.
     */
    (void)Acc_Read(
        BMI088_ACC_CHIP_ID_REG,
        &dummy,
        1U);

    HAL_Delay(2);

    result.acc_status = Acc_Read(
        BMI088_ACC_CHIP_ID_REG,
        &result.acc_id,
        1U);

    result.gyro_status = Gyro_Read(
        BMI088_GYRO_CHIP_ID_REG,
        &result.gyro_id,
        1U);

    return result;
}

/* ============================================
 * BMI088 HARDWARE INITIALIZATION
 * ============================================ */

HAL_StatusTypeDef BMI088_HW_Init(void)
{
    BMI088_ID_Result_t id =
        BMI088_CheckID();

    if (id.acc_status != HAL_OK ||
        id.gyro_status != HAL_OK ||
        id.acc_id != BMI088_ACC_CHIP_ID ||
        id.gyro_id != BMI088_GYRO_CHIP_ID)
    {
        return HAL_ERROR;
    }

    /*
     * Accelerometer:
     * Normal mode
     * +/-3g
     * 100Hz
     */

    if (Acc_WriteVerify(
            BMI088_ACC_PWR_CONF_REG,
            0x00U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(2);

    if (Acc_WriteVerify(
            BMI088_ACC_PWR_CTRL_REG,
            0x04U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(5);

    if (Acc_WriteVerify(
            BMI088_ACC_CONF_REG,
            BMI088_ACC_CONF_100HZ) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (Acc_WriteVerify(
            BMI088_ACC_RANGE_REG,
            BMI088_ACC_RANGE_3G) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /*
     * Gyroscope:
     * Normal mode
     * +/-250 deg/s
     * 100Hz
     */

    if (Gyro_WriteVerify(
            BMI088_GYRO_LPM1_REG,
            0x00U,
            0xFFU) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(30);

    if (Gyro_WriteVerify(
            BMI088_GYRO_RANGE_REG,
            BMI088_GYRO_RANGE_250,
            0xFFU) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (Gyro_WriteVerify(
            BMI088_GYRO_BW_REG,
            BMI088_GYRO_BW_100HZ,
            0x07U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(20);

    return HAL_OK;
}

/* ============================================
 * SIGNED 16-BIT CONVERSION
 * ============================================ */

static int16_t ToInt16(
    uint8_t lsb,
    uint8_t msb)
{
    uint16_t value =
        ((uint16_t)msb << 8) |
        (uint16_t)lsb;

    if (value >= 0x8000U)
    {
        return (int16_t)(
            (int32_t)value - 65536L);
    }

    return (int16_t)value;
}

/* ============================================
 * READ ACCEL + GYRO
 * ============================================ */

HAL_StatusTypeDef BMI088_ReadData(
    BMI088_RawData_t *data)
{
    uint8_t acc[6] = {0};
    uint8_t gyro[6] = {0};

    if (data == NULL)
        return HAL_ERROR;

    if (Acc_Read(
            BMI088_ACC_DATA_REG,
            acc,
            6U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (Gyro_Read(
            BMI088_GYRO_DATA_REG,
            gyro,
            6U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    BMI088_RawData_t temp = {0};

    temp.ax_raw = ToInt16(acc[0], acc[1]);
    temp.ay_raw = ToInt16(acc[2], acc[3]);
    temp.az_raw = ToInt16(acc[4], acc[5]);

    temp.gx_raw = ToInt16(gyro[0], gyro[1]);
    temp.gy_raw = ToInt16(gyro[2], gyro[3]);
    temp.gz_raw = ToInt16(gyro[4], gyro[5]);

    /* +/-3g: 10920 LSB/g */
    const float acc_scale =
        BMI088_GRAVITY / 10920.0f;

    /* +/-250 deg/s: 131.072 LSB/(deg/s) */
    const float gyro_scale =
        BMI088_DEG_TO_RAD / 131.072f;

    temp.ax = temp.ax_raw * acc_scale;
    temp.ay = temp.ay_raw * acc_scale;
    temp.az = temp.az_raw * acc_scale;

    temp.gx = temp.gx_raw * gyro_scale;
    temp.gy = temp.gy_raw * gyro_scale;
    temp.gz = temp.gz_raw * gyro_scale;

    temp.timestamp_ms = HAL_GetTick();

    *data = temp;

    return HAL_OK;
}

/* ============================================
 * DIAGNOSTIC FINISH
 * ============================================ */

static void BMI088_DiagFinish(
    uint8_t success)
{
    uint32_t n = imu_diag.samples;

    if (n > 1U)
    {
        for (uint8_t i = 0U; i < 6U; i++)
        {
            float variance =
                diag_m2[i] / (float)(n - 1U);

            if (variance < 0.0f)
                variance = 0.0f;

            imu_diag.stddev[i] =
                sqrtf(variance);
        }
    }

    imu_diag.elapsed_ms =
        HAL_GetTick() - imu_diag.start_ms;

    imu_diag.success = success;
    imu_diag.completed = 1U;
    imu_diag.enabled = 0U;
}

/* ============================================
 * START 100HZ DIAGNOSTIC
 * ============================================ */

void BMI088_DiagStart(void)
{
    memset(&imu_diag, 0, sizeof(imu_diag));
    memset(diag_m2, 0, sizeof(diag_m2));

    uint32_t now = HAL_GetTick();

    imu_diag.start_ms = now;

    next_sample_ms =
        now + BMI088_SAMPLE_PERIOD_MS;

    last_sample_ms = 0U;

    imu_diag.enabled = 1U;
    imu_diag.completed = 0U;
    imu_diag.success = 0U;
}

/* ============================================
 * NON-INTERRUPT DIAGNOSTIC TASK
 * Called from main loop.
 *
 * Takes one sample when the scheduled
 * time arrives.
 *
 * No HAL_Delay() in this task.
 * ============================================ */

void BMI088_HW_Task(void)
{
    if (imu_diag.enabled == 0U ||
        imu_diag.completed != 0U)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    /* Test timeout */
    if ((uint32_t)(
            now - imu_diag.start_ms)
        >= BMI088_TEST_TIMEOUT_MS)
    {
        BMI088_DiagFinish(0U);
        return;
    }

    /* Check sampling deadline */
    if ((int32_t)(
            now - next_sample_ms) < 0)
    {
        return;
    }

    /*
     * Advance the next deadline.
     * Skip missed periods.
     */
    next_sample_ms +=
        BMI088_SAMPLE_PERIOD_MS;

    if ((int32_t)(
            now - next_sample_ms) >= 0)
    {
        next_sample_ms =
            now + BMI088_SAMPLE_PERIOD_MS;
    }

    BMI088_RawData_t sample = {0};

    uint32_t start_read_ms =
        HAL_GetTick();

    HAL_StatusTypeDef status =
        BMI088_ReadData(&sample);

    uint32_t end_read_ms =
        HAL_GetTick();

    uint32_t read_ms =
        end_read_ms - start_read_ms;

    if (read_ms > imu_diag.max_read_ms)
    {
        imu_diag.max_read_ms = read_ms;
    }

    if (status != HAL_OK)
    {
        imu_diag.errors++;
        return;
    }

    /* Sampling interval */
    if (imu_diag.samples > 0U)
    {
        uint32_t period_ms =
            end_read_ms - last_sample_ms;

        if (period_ms >
            imu_diag.max_period_ms)
        {
            imu_diag.max_period_ms =
                period_ms;
        }
    }

    last_sample_ms = end_read_ms;

    float values[6] =
    {
        sample.ax,
        sample.ay,
        sample.az,
        sample.gx,
        sample.gy,
        sample.gz
    };

    imu_diag.samples++;

    float n = (float)imu_diag.samples;

    /*
     * Welford online mean and variance.
     * Memory usage is constant.
     */
    for (uint8_t i = 0U; i < 6U; i++)
    {
        float delta =
            values[i] - imu_diag.mean[i];

        imu_diag.mean[i] += delta / n;

        float delta2 =
            values[i] - imu_diag.mean[i];

        diag_m2[i] +=
            delta * delta2;
    }

    /* End at 3000 successful samples */
    if (imu_diag.samples >=
        BMI088_TARGET_SAMPLES)
    {
        BMI088_DiagFinish(1U);
    }
}
