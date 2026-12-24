#ifndef MPU6500_H
#define MPU6500_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* =========================================================
 * MPU6500 CONFIGURATION
 * ========================================================= */

#define MPU_ADR (0x68 << 1)

/* =========================================================
 * RAW SENSOR DATA
 * ========================================================= */

typedef struct
{
    int16_t ACCEL_X;
    int16_t ACCEL_Y;
    int16_t ACCEL_Z;

    int16_t TEMP;

    int16_t GYRO_X;
    int16_t GYRO_Y;
    int16_t GYRO_Z;

} MPU_Data;


/* =========================================================
 * CONVERTED SENSOR DATA
 * ========================================================= */

typedef struct
{
    float ACCEL_X;
    float ACCEL_Y;
    float ACCEL_Z;

    float TEMP;

    float GYRO_X;
    float GYRO_Y;
    float GYRO_Z;

} MPU_ConvertedData;


/* =========================================================
 * GLOBAL SENSOR VARIABLES
 * ========================================================= */

extern float ax;
extern float ay;
extern float az;

extern float gx;
extern float gy;
extern float gz;

extern float GYRO_OFFSET_X;
extern float GYRO_OFFSET_Y;
extern float GYRO_OFFSET_Z;


/* =========================================================
 * LOW LEVEL I2C FUNCTIONS
 * ========================================================= */

HAL_StatusTypeDef MPU_Write(uint8_t reg, uint8_t data);

HAL_StatusTypeDef MPU_Read(uint8_t reg, uint8_t *data);


/* =========================================================
 * MPU6500 FUNCTIONS
 * ========================================================= */

void MPU_Init(void);

HAL_StatusTypeDef MPU_ReadData(MPU_Data *data);

HAL_StatusTypeDef MPU_Callibrate(MPU_Data *MPUdataProc);

_Bool MPU_ConvertData(
    const MPU_Data *raw,
    MPU_ConvertedData *converted
);

#endif /* MPU6500_H */
