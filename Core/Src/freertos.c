/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <UARTConnect.h>
#include <MPU6500.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern char msg[256];
extern MPU_Data MPUdata;
extern MPU_ConvertedData MPUConvertData;

extern float GYRO_OFFSET_X;
extern float GYRO_OFFSET_Y;
extern float GYRO_OFFSET_Z;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for LedTask */
osThreadId_t LedTaskHandle;
const osThreadAttr_t LedTask_attributes = {
  .name = "LedTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for MPUDataLog */
osThreadId_t MPUDataLogHandle;
const osThreadAttr_t MPUDataLog_attributes = {
  .name = "MPUDataLog",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartLed(void *argument);
void StartMPUDataLog(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of LedTask */
 // LedTaskHandle = osThreadNew(StartLed, NULL, &LedTask_attributes);

  /* creation of MPUDataLog */


  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */


  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */

	MPU_Init();

	HAL_Delay(500);

	MPU_Callibrate(&MPUdata);

	MPUDataLogHandle = osThreadNew(StartMPUDataLog, NULL, &MPUDataLog_attributes);

	vTaskDelete(NULL);
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartLed */
/**
* @brief Function implementing the LedTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartLed */
void StartLed(void *argument)
{
  /* USER CODE BEGIN StartLed */
  /* Infinite loop */
  for(;;)
  {
    osDelay(100);
  }
  /* USER CODE END StartLed */
}

/* USER CODE BEGIN Header_StartMPUDataLog */
/**
* @brief Function implementing the MPUDataLog thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMPUDataLog */
void StartMPUDataLog(void *argument)
{
  /* USER CODE BEGIN StartMPUDataLog */
  /* Infinite loop */
  for(;;)
  {
	  if (MPU_ReadData(&MPUdata) == HAL_OK){
//		  if(MPU_ConvertData(&MPU_Data,&MPUConvertData)){
			  float ax = MPUdata.ACCEL_X / 8192.0f;
			 			  float ay = MPUdata.ACCEL_Y / 8192.0f;
			 			  float az = MPUdata.ACCEL_Z / 8192.0f;

			 			  float gx = (MPUdata.GYRO_X - GYRO_OFFSET_X) / 65.5f;
			 			  float gy = (MPUdata.GYRO_Y - GYRO_OFFSET_Y) / 65.5f;
			 			  float gz = (MPUdata.GYRO_Z - GYRO_OFFSET_Z) / 65.5f;

			 			  sprintf(msg,"ACC: %.2f %.2f %.2f | GYRO: %.2f %.2f %.2f\r\n", ax,ay,az,gx,gy,gz);
			 			  UART1_Send(msg);
//		  }

		  }
		  else{
			  UART1_Send("MPU_ReadData - err\r\n");
		  }

    osDelay(100);
  }
  /* USER CODE END StartMPUDataLog */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

