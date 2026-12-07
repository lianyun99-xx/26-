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
#include "motor6014.h"
#include "usart.h"
#include "3508_driver.h"
#include "Attitude_solution.h"
#include "fdcan.h"
#include "kinematics.h"
#include "control.h"
#include "gait.h"
#include "leg.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
JointPositions_t joint;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* USER CODE END Variables */
/* Definitions for ControlTask */
osThreadId_t ControlTaskHandle;
const osThreadAttr_t ControlTask_attributes = {
  .name = "ControlTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityHigh2,
};
/* Definitions for BMI088 */
osThreadId_t BMI088Handle;
const osThreadAttr_t BMI088_attributes = {
  .name = "BMI088",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh1,
};
/* Definitions for AttitudeControl */
osThreadId_t AttitudeControlHandle;
const osThreadAttr_t AttitudeControl_attributes = {
  .name = "AttitudeControl",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh1,
};
/* Definitions for Moror */
osThreadId_t MororHandle;
const osThreadAttr_t Moror_attributes = {
  .name = "Moror",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void D3508_ApplicationControl(float dt);

/* USER CODE END FunctionPrototypes */

void StartControlTask(void *argument);
void StartBMI088Task(void *argument);
void StartAttitudeControlTask(void *argument);
void StartMotorTask(void *argument);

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
  /* creation of ControlTask */
  ControlTaskHandle = osThreadNew(StartControlTask, NULL, &ControlTask_attributes);

  /* creation of BMI088 */
  BMI088Handle = osThreadNew(StartBMI088Task, NULL, &BMI088_attributes);

  /* creation of AttitudeControl */
  AttitudeControlHandle = osThreadNew(StartAttitudeControlTask, NULL, &AttitudeControl_attributes);

  /* creation of Moror */
  MororHandle = osThreadNew(StartMotorTask, NULL, &Moror_attributes);

  /* USER CODE BEGIN RTOS_THREADS */

  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartControlTask */
/**
  * @brief  Function implementing the ControlTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
  const TickType_t period = pdMS_TO_TICKS(2U);
  TickType_t wake = xTaskGetTickCount();
  bool move_done = false;
//  Gait_Config_t gait_config;
//  Gait_GetDefaultConfig(&gait_config, &leg[1]);
  for (;;)
  {
//    (void)Leg_UpdatePosition(1);
	  {
	      if (!move_done)
	      {
	          move_done = Control_MoveFootLinear(
	              1U,
	              (Position){0.00f, 0.070f, 0.350f},
	              500U);
	      }
	      else
	      {
	          (void)Control_VMC_TaskStep(
	              &motor6014,
	              HAL_GetTick());
	      }

	      vTaskDelayUntil(&wake, period);
  }
  }
  /* USER CODE END StartControlTask */
}

/* USER CODE BEGIN Header_StartBMI088Task */
/**
* @brief Function implementing the BMI088 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartBMI088Task */
void StartBMI088Task(void *argument)
{
  /* USER CODE BEGIN StartBMI088Task */
  TickType_t wake = xTaskGetTickCount();
  for(;;)
  {
    (void)BMI088Read(); /* Sample + calibration + attitude; no initialization. */
    (void)osThreadFlagsSet(AttitudeControlHandle, 1U);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(BMI088_SAMPLE_PERIOD_MS));
  }
  /* USER CODE END StartBMI088Task */
}

/* USER CODE BEGIN Header_StartAttitudeControlTask */
/**
* @brief Function implementing the AttitudeControl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartAttitudeControlTask */
void StartAttitudeControlTask(void *argument)
{
  /* USER CODE BEGIN StartAttitudeControlTask */
  for(;;)
  {
    (void)osThreadFlagsWait(1U, osFlagsWaitAny, pdMS_TO_TICKS(5));

  }
  /* USER CODE END StartAttitudeControlTask */
}

/* USER CODE BEGIN Header_StartMotorTask */
/**
* @brief Function implementing the Moror thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void *argument)
{
  /* USER CODE BEGIN StartMotorTask */
  /* Infinite loop */
  for(;;)
  {

	  Motor6014_SendCommand(&huart3,1);
      Motor6014_SendCommand(&huart1,4);
	  Motor6014_SendCommand(&huart2,7);
	  Motor6014_SendCommand(&huart5,10);
	  Motor6014_SendCommand(&huart3,2);
	  Motor6014_SendCommand(&huart1,5);
	  Motor6014_SendCommand(&huart2,8);
	  Motor6014_SendCommand(&huart5,11);
	  Motor3508_SendCommand(&hfdcan1);
	  Motor3508_SendCommand(&hfdcan2);
	  Motor6014_SendCommand(&huart3,3);
	  Motor6014_SendCommand(&huart1,6);
	  Motor6014_SendCommand(&huart2,9);
	  Motor6014_SendCommand(&huart5,12);
  }
  /* USER CODE END StartMotorTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */


/* USER CODE END Application */

