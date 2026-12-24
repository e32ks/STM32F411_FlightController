#include "MPU6500.h"
#include "UARTConnect.h"

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <limits.h>

extern I2C_HandleTypeDef hi2c1;

/* =========================================================
 * MPU6500 CONFIGURATION
 * ========================================================= */

#define MPU_REG_SMPLRT_DIV     0x19
#define MPU_REG_CONFIG         0x1A
#define MPU_REG_GYRO_CONFIG    0x1B
#define MPU_REG_ACCEL_CONFIG   0x1C
#define MPU_REG_ACCEL_CONFIG2  0x1D
#define MPU_REG_ACCEL_XOUT_H   0x3B
#define MPU_REG_PWR_MGMT_1     0x6B
#define MPU_REG_WHO_AM_I       0x75

#define MPU_WHO_AM_I_VALUE    0x70

#define MPU_GYRO_SENSITIVITY  65.5f
#define MPU_ACCEL_SENSITIVITY 8192.0f

#define MPU_I2C_TIMEOUT       100
#define MPU_CALIBRATION_SAMPLES 2000

/* =========================================================
 * GLOBAL VARIABLES
 * ========================================================= */

float ax = 0.0f;
float ay = 0.0f;
float az = 0.0f;

float gx = 0.0f;
float gy = 0.0f;
float gz = 0.0f;

float GYRO_OFFSET_X = 0.0f;
float GYRO_OFFSET_Y = 0.0f;
float GYRO_OFFSET_Z = 0.0f;

/* =========================================================
 * INTERNAL FUNCTIONS
 * ========================================================= */

static int16_t MPU_ParseInt16(uint8_t msb, uint8_t lsb)
{
    uint16_t value = ((uint16_t)msb << 8) | (uint16_t)lsb;

    if (value <= INT16_MAX)
    {
        return (int16_t)value;
    }

    return (int16_t)((int32_t)value - 65536);
}


static HAL_StatusTypeDef MPU_CheckRegister(uint8_t reg,
                                           uint8_t expectedValue)
{
    uint8_t value = 0;

    HAL_StatusTypeDef status = MPU_Read(reg, &value);

    if (status != HAL_OK)
    {
        return status;
    }

    if (value != expectedValue)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}


/* =========================================================
 * LOW LEVEL I2C
 * ========================================================= */

HAL_StatusTypeDef MPU_Write(uint8_t reg, uint8_t data)
{
    return HAL_I2C_Mem_Write(
        &hi2c1,
        MPU_ADR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &data,
        1,
        MPU_I2C_TIMEOUT
    );
}


HAL_StatusTypeDef MPU_Read(uint8_t reg, uint8_t *data)
{
    if (data == NULL)
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Read(
        &hi2c1,
        MPU_ADR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        1,
        MPU_I2C_TIMEOUT
    );
}


/* =========================================================
 * MPU6500 INITIALIZATION
 * ========================================================= */

void MPU_Init(void)
{
    uint8_t deviceID = 0;

    /* Check connection */

    if (MPU_Read(MPU_REG_WHO_AM_I, &deviceID) != HAL_OK)
    {
        UART1_Send("MPU6500: I2C read error\r\n");
        return;
    }

    if (deviceID != MPU_WHO_AM_I_VALUE)
    {
        UART1_Send("MPU6500: incorrect WHO_AM_I\r\n");
        return;
    }

    /* Wake up sensor */

    if (MPU_Write(MPU_REG_PWR_MGMT_1, 0x01) != HAL_OK)
    {
        UART1_Send("MPU6500: power configuration error\r\n");
        return;
    }

    HAL_Delay(100);

    /* Sample rate divider */

    if (MPU_Write(MPU_REG_SMPLRT_DIV, 0x00) != HAL_OK)
    {
        UART1_Send("MPU6500: sample rate error\r\n");
        return;
    }

    /* Gyroscope DLPF */

    if (MPU_Write(MPU_REG_CONFIG, 0x03) != HAL_OK)
    {
        UART1_Send("MPU6500: gyro filter error\r\n");
        return;
    }

    /* Gyroscope range: +-500 degrees/sec */

    if (MPU_Write(MPU_REG_GYRO_CONFIG, 0x08) != HAL_OK)
    {
        UART1_Send("MPU6500: gyro configuration error\r\n");
        return;
    }

    /* Accelerometer range: +-4g */

    if (MPU_Write(MPU_REG_ACCEL_CONFIG, 0x08) != HAL_OK)
    {
        UART1_Send("MPU6500: accel configuration error\r\n");
        return;
    }

    /* Accelerometer DLPF */

    if (MPU_Write(MPU_REG_ACCEL_CONFIG2, 0x03) != HAL_OK)
    {
        UART1_Send("MPU6500: accel filter error\r\n");
        return;
    }

    /* Verify configuration */

    if (MPU_CheckRegister(MPU_REG_GYRO_CONFIG, 0x08) != HAL_OK ||
        MPU_CheckRegister(MPU_REG_ACCEL_CONFIG, 0x08) != HAL_OK ||
        MPU_CheckRegister(MPU_REG_CONFIG, 0x03) != HAL_OK)
    {
        UART1_Send("MPU6500: register verification error\r\n");
        return;
    }

    UART1_Send("MPU6500 initialized successfully\r\n");
}


/* =========================================================
 * RAW DATA READING
 * ========================================================= */

HAL_StatusTypeDef MPU_ReadData(MPU_Data *data)
{
    if (data == NULL)
    {
        return HAL_ERROR;
    }

    uint8_t buffer[14];

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1,
        MPU_ADR,
        MPU_REG_ACCEL_XOUT_H,
        I2C_MEMADD_SIZE_8BIT,
        buffer,
        sizeof(buffer),
        MPU_I2C_TIMEOUT
    );

    if (status != HAL_OK)
    {
        return status;
    }

    data->ACCEL_X = MPU_ParseInt16(buffer[0], buffer[1]);
    data->ACCEL_Y = MPU_ParseInt16(buffer[2], buffer[3]);
    data->ACCEL_Z = MPU_ParseInt16(buffer[4], buffer[5]);

    data->TEMP = MPU_ParseInt16(buffer[6], buffer[7]);

    data->GYRO_X = MPU_ParseInt16(buffer[8], buffer[9]);
    data->GYRO_Y = MPU_ParseInt16(buffer[10], buffer[11]);
    data->GYRO_Z = MPU_ParseInt16(buffer[12], buffer[13]);

    return HAL_OK;
}


/* =========================================================
 * GYROSCOPE CALIBRATION
 * ========================================================= */

HAL_StatusTypeDef MPU_Callibrate(MPU_Data *MPUdataProc)
{
    if (MPUdataProc == NULL)
    {
        return HAL_ERROR;
    }

    UART1_Send("MPU6500 calibration started\r\n");

    int32_t sum_x = 0;
    int32_t sum_y = 0;
    int32_t sum_z = 0;

    uint16_t successfulSamples = 0;

    for (uint16_t i = 0; i < MPU_CALIBRATION_SAMPLES; i++)
    {
        if (MPU_ReadData(MPUdataProc) == HAL_OK)
        {
            sum_x += MPUdataProc->GYRO_X;
            sum_y += MPUdataProc->GYRO_Y;
            sum_z += MPUdataProc->GYRO_Z;

            successfulSamples++;
        }

        HAL_Delay(2);
    }

    if (successfulSamples == 0)
    {
        UART1_Send("MPU6500 calibration failed\r\n");
        return HAL_ERROR;
    }

    GYRO_OFFSET_X = (float)sum_x / successfulSamples;
    GYRO_OFFSET_Y = (float)sum_y / successfulSamples;
    GYRO_OFFSET_Z = (float)sum_z / successfulSamples;

    UART1_Send("MPU6500 calibration completed\r\n");

    return HAL_OK;
}


/* =========================================================
 * RAW DATA CONVERSION
 * ========================================================= */

_Bool MPU_ConvertData(const MPU_Data *raw,
                      MPU_ConvertedData *converted)
{
    if (raw == NULL || converted == NULL)
    {
        return false;
    }

    /* Accelerometer: raw values -> g */

    converted->ACCEL_X =
        (float)raw->ACCEL_X / MPU_ACCEL_SENSITIVITY;

    converted->ACCEL_Y =
        (float)raw->ACCEL_Y / MPU_ACCEL_SENSITIVITY;

    converted->ACCEL_Z =
        (float)raw->ACCEL_Z / MPU_ACCEL_SENSITIVITY;

    /* Gyroscope: raw values -> degrees/sec */

    converted->GYRO_X =
        ((float)raw->GYRO_X - GYRO_OFFSET_X) /
        MPU_GYRO_SENSITIVITY;

    converted->GYRO_Y =
        ((float)raw->GYRO_Y - GYRO_OFFSET_Y) /
        MPU_GYRO_SENSITIVITY;

    converted->GYRO_Z =
        ((float)raw->GYRO_Z - GYRO_OFFSET_Z) /
        MPU_GYRO_SENSITIVITY;

    /* Temperature: raw values -> Celsius */

    converted->TEMP =
        ((float)raw->TEMP / 333.87f) + 21.0f;

    return true;
}
