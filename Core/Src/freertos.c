
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "UARTConnect.h"
#include "MPU6500.h"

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

static MPU_Data MPUdata;
static MPU_ConvertedData MPUConvertData;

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

void MX_FREERTOS_Init(void);

/**
  * @brief FreeRTOS initialization
  */
void MX_FREERTOS_Init(void)
{
    /* USER CODE BEGIN Init */
    /* USER CODE END Init */

    /* USER CODE BEGIN RTOS_MUTEX */
    /* USER CODE END RTOS_MUTEX */

    /* USER CODE BEGIN RTOS_SEMAPHORES */
    /* USER CODE END RTOS_SEMAPHORES */

    /* USER CODE BEGIN RTOS_TIMERS */
    /* USER CODE END RTOS_TIMERS */

    /* USER CODE BEGIN RTOS_QUEUES */
    /* USER CODE END RTOS_QUEUES */

    /* Create the thread(s) */

    defaultTaskHandle = osThreadNew(
        StartDefaultTask,
        NULL,
        &defaultTask_attributes
    );

    /* LedTask пока отключена */

    /* USER CODE BEGIN RTOS_THREADS */
    /* USER CODE END RTOS_THREADS */

    /* USER CODE BEGIN RTOS_EVENTS */
    /* USER CODE END RTOS_EVENTS */
}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief Function implementing the defaultTask thread.
  */
/* USER CODE END Header_StartDefaultTask */

void StartDefaultTask(void *argument)
{
    (void)argument;

    /* Initialize MPU6500 */
    MPU_Init();

    osDelay(500);

    /* Calibrate gyroscope */
    if (MPU_Callibrate(&MPUdata) != HAL_OK)
    {
        UART1_Send("MPU calibration failed!\r\n");

        for (;;)
        {
            osDelay(1000);
        }
    }

    UART1_Send("MPU ready. Starting data log.\r\n");

    /* Create sensor logging task */
    MPUDataLogHandle = osThreadNew(
        StartMPUDataLog,
        NULL,
        &MPUDataLog_attributes
    );

    if (MPUDataLogHandle == NULL)
    {
        UART1_Send("MPUDataLog task creation failed!\r\n");

        for (;;)
        {
            osDelay(1000);
        }
    }

    /* Initialization task is no longer needed */
    vTaskDelete(NULL);
}

/* USER CODE BEGIN Header_StartLed */
/**
  * @brief Function implementing the LedTask thread.
  */
/* USER CODE END Header_StartLed */

void StartLed(void *argument)
{
    (void)argument;

    for (;;)
    {
        osDelay(100);
    }
}

/* USER CODE BEGIN Header_StartMPUDataLog */
/**
  * @brief Function implementing the MPUDataLog thread.
  */
/* USER CODE END Header_StartMPUDataLog */

void StartMPUDataLog(void *argument)
{
    (void)argument;

    char logMsg[160];

    for (;;)
    {
        /* Read raw sensor data */
        if (MPU_ReadData(&MPUdata) == HAL_OK)
        {
            /* Convert raw data into physical values */
            if (MPU_ConvertData(&MPUdata, &MPUConvertData))
            {
                snprintf(
                    logMsg,
                    sizeof(logMsg),
                    "ACC: %.2f %.2f %.2f | GYRO: %.2f %.2f %.2f\r\n",
                    MPUConvertData.ACCEL_X,
                    MPUConvertData.ACCEL_Y,
                    MPUConvertData.ACCEL_Z,
                    MPUConvertData.GYRO_X,
                    MPUConvertData.GYRO_Y,
                    MPUConvertData.GYRO_Z
                );

                UART1_Send(logMsg);
            }
            else
            {
                UART1_Send("MPU conversion error!\r\n");
            }
        }
        else
        {
            UART1_Send("MPU I2C read error!\r\n");

            /* Avoid flooding UART with error messages */
            osDelay(1000);
            continue;
        }

        /* Logging frequency: 10 Hz */
        osDelay(100);
    }
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* USER CODE END Application */
