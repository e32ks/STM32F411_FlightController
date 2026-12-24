/*
 * MPU6500.c
 *
 *  Created on: Dec 17, 2026
 *      Author: e32ks
 */
#include <MPU6500.h>
#include <UARTConnect.h>
#include <stdio.h>
#include <stdbool.h>

float ax, ay, az;
float gx, gy, gz;

float GYRO_OFFSET_X = 0;
float GYRO_OFFSET_Y = 0;
float GYRO_OFFSET_Z = 0;

extern char msg[254];

void MPU_Write(uint8_t reg, uint8_t data){
	HAL_I2C_Mem_Write(&hi2c1,MPU_ADR,reg,I2C_MEMADD_SIZE_8BIT,&data,1,100);
}

uint8_t MPU_Read(uint8_t reg){
	uint8_t data = 0;
	HAL_I2C_Mem_Read(&hi2c1,MPU_ADR,reg,I2C_MEMADD_SIZE_8BIT,&data,1,100);
	return data;
}

void MPU_Init(void){

	uint8_t initErr = 0;

	MPU_Write(0x6B, 0x01); //wakeup

	MPU_Write(0x1A, 0X03);
	if(MPU_Read(0x1A) == 0x03){
		UART1_Send("0x1A - 0x03; OK\r\n");
	}
	else{
		sprintf(msg,"0x1A - 0x%02X; err\r\n", MPU_Read(0x1A));
		UART1_Send(msg);
		initErr = 1;
	}

	MPU_Write(0x1B, 0x08);
	if(MPU_Read(0x1B) == 0x08){
		UART1_Send("0x1B - 0x08; OK\r\n");
	}
	else{
		sprintf(msg,"0x1B - 0x%02X; err\r\n", MPU_Read(0x1B));
		UART1_Send(msg);
		initErr = 1;
	}

	MPU_Write(0x1C, 0x08);
	if(MPU_Read(0x1C) == 0x08){
		UART1_Send("0x1C - 0x08; OK\r\n");
	}
	else{
		sprintf(msg,"0x1C - 0x%02X; err\r\n", MPU_Read(0x1C));
		UART1_Send(msg);
		initErr = 1;
	}

	MPU_Write(0x1D, 0x03);
	if(MPU_Read(0x1D) == 0x03){
		UART1_Send("0x1D - 0x03; OK\r\n");
	}
	else{
		sprintf(msg,"0x1D - 0x%02X; err\r\n", MPU_Read(0x1D));
		UART1_Send(msg);
		initErr = 1;
	}

	if(initErr){

		UART1_Send("MPU Init - Error\r\n");

		while(1){
			HAL_GPIO_TogglePin(SIGNAL_GPIO_Port,SIGNAL_Pin);
			HAL_Delay(500);
		}
	}

	UART1_Send("MPU Init - Ok\r\n");
	HAL_GPIO_WritePin(SIGNAL_GPIO_Port,SIGNAL_Pin,SET);
	HAL_Delay(100);
	HAL_GPIO_WritePin(SIGNAL_GPIO_Port,SIGNAL_Pin,RESET);
}

HAL_StatusTypeDef MPU_ReadData(MPU_Data *data){

	uint8_t buffer[14];
	HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1,MPU_ADR,0x3B,I2C_MEMADD_SIZE_8BIT,buffer,14,100);

	if(status != HAL_OK){
		return status;
	}

	data->ACCEL_X = (uint16_t)((buffer[0] << 8) | buffer[1]);
	data->ACCEL_Y = (uint16_t)((buffer[2] << 8) | buffer[3]);
	data->ACCEL_Z = (uint16_t)((buffer[4] << 8) | buffer[5]);

	data->TEMP = (uint16_t)((buffer[6] << 8) | buffer[7]);

	data->GYRO_X = (uint16_t)((buffer[8] << 8) | buffer[9]);
	data->GYRO_Y = (uint16_t)((buffer[10] << 8) | buffer[11]);
	data->GYRO_Z = (uint16_t)((buffer[12] << 8) | buffer[13]);

	return HAL_OK;
}

void MPU_Callibrate(MPU_Data *MPUdataProc){
	UART1_Send("Callibrate MPU");

	uint16_t sampleCountSucc = 0;

	int32_t sum_x = 0;
	int32_t sum_y = 0;
	int32_t sum_z = 0;

	const uint16_t sampleCount = 2000;

	for(uint16_t i = 0; i < sampleCount; ++i){
		if(MPU_ReadData(MPUdataProc) == HAL_OK){
				sum_x += MPUdataProc->GYRO_X;
				sum_y += MPUdataProc->GYRO_Y;
				sum_z += MPUdataProc->GYRO_Z;

				++sampleCountSucc;
		}
		HAL_Delay(2);
	}

	GYRO_OFFSET_X = (float)sum_x / sampleCountSucc;
	GYRO_OFFSET_Y = (float)sum_y / sampleCountSucc;
	GYRO_OFFSET_Z = (float)sum_z / sampleCountSucc;

	sprintf(msg,"Offset: X - %f; Y - %f; Z - %f",GYRO_OFFSET_X,GYRO_OFFSET_Y,GYRO_OFFSET_Z);
	UART1_Send(msg);
}

_Bool MPU_ConvertData(const MPU_Data *raw, MPU_ConvertedData *converted){
	if(raw == NULL || converted == NULL) return false;

	converted->ACCEL_X = raw->ACCEL_X / 8192.0f;
	converted->ACCEL_Y = raw->ACCEL_Y / 8192.0f;
	converted->ACCEL_Z = raw->ACCEL_Z / 8192.0f;

	converted->GYRO_X = (raw->GYRO_X - GYRO_OFFSET_X) / 65.5f;
	converted->GYRO_Y = (raw->GYRO_Y - GYRO_OFFSET_Y) / 65.5f;
	converted->GYRO_Z = (raw->GYRO_Z - GYRO_OFFSET_Z) / 65.5f;
	return true;
}
