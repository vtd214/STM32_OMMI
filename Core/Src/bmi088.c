#include "bmi088.h"
#include "bmi08x.h"
#include "spi.h"

#include <math.h>
#include <string.h>
#include "imu_attitude.h"
#include "tiv_swd_mailbox.h"

#define BMI088_SPI_TIMEOUT_MS 20U
#define BMI088_SPI_PAYLOAD_MAX 7U

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} BMI088_SpiCs_t;

static BMI088_SpiCs_t accel_cs = {IMU_CS1_GPIO_Port, IMU_CS1_Pin};
static BMI088_SpiCs_t gyro_cs = {IMU_CS2_GPIO_Port, IMU_CS2_Pin};

BMI088_Diag_t imu_diag = {0};

static float diag_m2[6];
static uint32_t next_sample_ms;
static uint32_t last_sample_ms;

static BMI08_INTF_RET_TYPE BMI088_SpiRead(uint8_t reg,
                                          uint8_t *data,
                                          uint32_t len,
                                          void *context)
{
    const BMI088_SpiCs_t *cs = context;
    uint8_t tx[BMI088_SPI_PAYLOAD_MAX + 1U] = {0};
    uint8_t rx[BMI088_SPI_PAYLOAD_MAX + 1U];

    if (len == 0U || len > BMI088_SPI_PAYLOAD_MAX)
    {
        return -1;
    }

    tx[0] = reg;

    HAL_GPIO_WritePin(cs->port, cs->pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
        &hspi1, tx, rx, (uint16_t)(len + 1U), BMI088_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(cs->port, cs->pin, GPIO_PIN_SET);

    if (status != HAL_OK)
    {
        return -1;
    }

    /* Bỏ byte nhận trong lúc gửi địa chỉ.
     * Bosch SensorAPI xử lý byte dummy của accel.
     */
    memcpy(data, &rx[1], len);
    return BMI08_INTF_RET_SUCCESS;
}

static BMI08_INTF_RET_TYPE BMI088_SpiWrite(uint8_t reg,
                                           const uint8_t *data,
                                           uint32_t len,
                                           void *context)
{
    const BMI088_SpiCs_t *cs = context;
    uint8_t tx[BMI088_SPI_PAYLOAD_MAX + 1U];

    if (len == 0U || len > BMI088_SPI_PAYLOAD_MAX)
    {
        return -1;
    }

    tx[0] = reg;
    memcpy(&tx[1], data, len);

    HAL_GPIO_WritePin(cs->port, cs->pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(
        &hspi1, tx, (uint16_t)(len + 1U), BMI088_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(cs->port, cs->pin, GPIO_PIN_SET);

    return (status == HAL_OK) ? BMI08_INTF_RET_SUCCESS : -1;
}

static void BMI088_DelayUs(uint32_t us, void *context)
{
    (void)context;

    if (us != 0U)
    {
        HAL_Delay((us + 999U) / 1000U);
    }
}

static struct bmi08_dev bosch_imu = {
    .variant = BMI088_VARIANT,
    .intf = BMI08_SPI_INTF,
    .intf_ptr_accel = &accel_cs,
    .intf_ptr_gyro = &gyro_cs,
    .read = BMI088_SpiRead,
    .write = BMI088_SpiWrite,
    .delay_us = BMI088_DelayUs,
    .read_write_len = BMI088_SPI_PAYLOAD_MAX
};

BMI088_ID_Result_t BMI088_CheckID(void)
{
    BMI088_ID_Result_t result = {0};

    HAL_GPIO_WritePin(accel_cs.port, accel_cs.pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(gyro_cs.port, gyro_cs.pin, GPIO_PIN_SET);
    HAL_Delay(10U);

    bosch_imu.accel_chip_id = 0U;
    bosch_imu.gyro_chip_id = 0U;

    int8_t accel_status = bmi08xa_init(&bosch_imu);
    int8_t gyro_status = bmi08g_init(&bosch_imu);

    result.acc_status = (accel_status == BMI08_OK) ? HAL_OK : HAL_ERROR;
    result.gyro_status = (gyro_status == BMI08_OK) ? HAL_OK : HAL_ERROR;
    result.acc_id = bosch_imu.accel_chip_id;
    result.gyro_id = bosch_imu.gyro_chip_id;

    return result;
}

static HAL_StatusTypeDef BMI088_AccelWriteVerify(uint8_t reg, uint8_t value)
{
    uint8_t actual = 0U;

    if (bmi08a_get_set_regs(reg, &value, 1U, &bosch_imu, SET_FUNC) != BMI08_OK ||
        bmi08a_get_set_regs(reg, &actual, 1U, &bosch_imu, GET_FUNC) != BMI08_OK ||
        actual != value)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}
static HAL_StatusTypeDef BMI088_GyroWriteVerify(uint8_t reg,
                                                uint8_t value,
                                                uint8_t mask)
{
    uint8_t actual = 0U;

    if (bmi08g_set_regs(reg, &value, 1U, &bosch_imu) != BMI08_OK ||
        bmi08g_get_regs(reg, &actual, 1U, &bosch_imu) != BMI08_OK ||
        (actual & mask) != (value & mask))
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef BMI088_HW_Init(void)
{
    BMI088_ID_Result_t id = BMI088_CheckID();

    if (id.acc_status != HAL_OK || id.gyro_status != HAL_OK ||
        id.acc_id != BMI088_ACC_CHIP_ID || id.gyro_id != BMI088_GYRO_CHIP_ID)
    {
        return HAL_ERROR;
    }

    /* Accel normal mode, +/-3 g, 100 Hz. */
    if (BMI088_AccelWriteVerify(BMI088_ACC_PWR_CONF_REG, 0x00U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(2U);

    if (BMI088_AccelWriteVerify(BMI088_ACC_PWR_CTRL_REG, 0x04U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(5U);

    if (BMI088_AccelWriteVerify(BMI088_ACC_CONF_REG,
                                BMI088_ACC_CONF_100HZ) != HAL_OK ||
        BMI088_AccelWriteVerify(BMI088_ACC_RANGE_REG,
                                BMI088_ACC_RANGE_3G) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* Gyro normal mode, +/-250 deg/s, 100 Hz. */
    if (BMI088_GyroWriteVerify(BMI088_GYRO_LPM1_REG, 0x00U, 0xFFU) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(30U);

    if (BMI088_GyroWriteVerify(BMI088_GYRO_RANGE_REG,
                               BMI088_GYRO_RANGE_250, 0xFFU) != HAL_OK ||
        BMI088_GyroWriteVerify(BMI088_GYRO_BW_REG,
                               BMI088_GYRO_BW_100HZ, 0x07U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(20U);

    return HAL_OK;
}

HAL_StatusTypeDef BMI088_ReadData(BMI088_RawData_t *data)
{
    struct bmi08_sensor_data accel = {0};
    struct bmi08_sensor_data gyro = {0};

    if (data == NULL ||
    	    bmi08a_get_data(&accel, &bosch_imu) != BMI08_OK ||
    	    bmi08g_get_data(&gyro, &bosch_imu) != BMI08_OK)
    	{
    	    return HAL_ERROR;
    	}

    const float accel_scale = BMI088_GRAVITY / 10920.0f;
    const float gyro_scale = BMI088_DEG_TO_RAD / 131.072f;

    *data = (BMI088_RawData_t){
        .ax_raw = accel.x,
        .ay_raw = accel.y,
        .az_raw = accel.z,
        .gx_raw = gyro.x,
        .gy_raw = gyro.y,
        .gz_raw = gyro.z,

        .ax = accel.x * accel_scale,
        .ay = accel.y * accel_scale,
        .az = accel.z * accel_scale,

        .gx = gyro.x * gyro_scale,
        .gy = gyro.y * gyro_scale,
        .gz = gyro.z * gyro_scale,

        .timestamp_ms = HAL_GetTick()
    };

    /* TIV SWD: publish only successful uncorrected SI measurements. */
    const float tiv_accel[3] = {data->ax, data->ay, data->az};
    const float tiv_gyro[3] = {data->gx, data->gy, data->gz};
    tiv_swd_publish(data->timestamp_ms, tiv_accel, tiv_gyro);

    return HAL_OK;
}

static void BMI088_DiagFinish(uint8_t success)
{
    uint32_t samples = imu_diag.samples;

    if (samples > 1U)
    {
        for (uint8_t i = 0U; i < 6U; ++i)
        {
            float variance = diag_m2[i] / (float)(samples - 1U);
            imu_diag.stddev[i] = sqrtf(fmaxf(variance, 0.0f));
        }
    }

    imu_diag.elapsed_ms = HAL_GetTick() - imu_diag.start_ms;
    imu_diag.success = success;
    imu_diag.completed = 1U;
    imu_diag.enabled = 0U;
}

void BMI088_DiagStart(void)
{
    memset(&imu_diag, 0, sizeof(imu_diag));
    memset(diag_m2, 0, sizeof(diag_m2));

    imu_diag.start_ms = HAL_GetTick();
    next_sample_ms = imu_diag.start_ms + BMI088_SAMPLE_PERIOD_MS;
    last_sample_ms = 0U;
    imu_diag.enabled = 1U;
}

void BMI088_HW_Task(void)
{
	if (imu_diag.completed != 0U)
	    {
	        IMU_AttitudeTask();
	        return;
	    }

	    if (imu_diag.enabled == 0U)
	    {
	        return;
	    }

    uint32_t now = HAL_GetTick();

    if (now - imu_diag.start_ms >= BMI088_TEST_TIMEOUT_MS)
    {
        BMI088_DiagFinish(0U);
        return;
    }

    if ((int32_t)(now - next_sample_ms) < 0)
    {
        return;
    }

    next_sample_ms += BMI088_SAMPLE_PERIOD_MS;
    if ((int32_t)(now - next_sample_ms) >= 0)
    {
        next_sample_ms = now + BMI088_SAMPLE_PERIOD_MS;
    }

    BMI088_RawData_t sample = {0};
    uint32_t start_read_ms = HAL_GetTick();
    HAL_StatusTypeDef status = BMI088_ReadData(&sample);
    uint32_t end_read_ms = HAL_GetTick();

    uint32_t read_ms = end_read_ms - start_read_ms;
    if (read_ms > imu_diag.max_read_ms)
    {
        imu_diag.max_read_ms = read_ms;
    }

    if (status != HAL_OK)
    {
        ++imu_diag.errors;
        return;
    }

    if (imu_diag.samples > 0U)
    {
        uint32_t period_ms = end_read_ms - last_sample_ms;
        if (period_ms > imu_diag.max_period_ms)
        {
            imu_diag.max_period_ms = period_ms;
        }
    }

    last_sample_ms = end_read_ms;

    const float values[6] = {
        sample.ax, sample.ay, sample.az,
        sample.gx, sample.gy, sample.gz
    };

    ++imu_diag.samples;
    float n = (float)imu_diag.samples;

    for (uint8_t i = 0U; i < 6U; ++i)
    {
        float delta = values[i] - imu_diag.mean[i];
        imu_diag.mean[i] += delta / n;
        diag_m2[i] += delta * (values[i] - imu_diag.mean[i]);
    }

    if (imu_diag.samples >= BMI088_TARGET_SAMPLES)
    {
        BMI088_DiagFinish(1U);
    }
}
