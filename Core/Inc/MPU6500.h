/*
 * MPU6500.h
 *
 *  Created on: Dec 17, 2026
 *      Author: e32ks
 */

#ifndef INC_MPU6500_H_
#define INC_MPU6500_H_



#endif /* INC_MPU6500_H_ */

#include <main.h>

#define MPU_ADR (0x68 << 1)

extern I2C_HandleTypeDef hi2c1;

typedef struct{
	int16_t ACCEL_X;
	int16_t ACCEL_Y;
	int16_t ACCEL_Z;

	int16_t TEMP;

	int16_t GYRO_X;
	int16_t GYRO_Y;
	int16_t GYRO_Z;
}MPU_Data;

typedef struct{
	float ACCEL_X;
	float ACCEL_Y;
	float ACCEL_Z;

	float TEMP;

	float GYRO_X;
	float GYRO_Y;
	float GYRO_Z;
}MPU_ConvertedData;

void MPU_Write(uint8_t reg, uint8_t data);
uint8_t MPU_Read(uint8_t reg);

void MPU_Init(void);
HAL_StatusTypeDef MPU_ReadData(MPU_Data *data);
void MPU_Callibrate(MPU_Data *MPUdataProc);
_Bool MPU_ConvertData(const MPU_Data *raw, MPU_ConvertedData *converted);
