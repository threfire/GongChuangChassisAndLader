/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "bsp_fdcan.h"
#include "mecanum_chassis.h"
#include "Safewarning.h"
#include "lidar_task.h"
#include "app_monitor.h"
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

/* USER CODE END Variables */
osThreadId ROBOT_TASKHandle;
osThreadId LED_TaskHandle;
osThreadId LIDAR_TASKHandle;
osThreadId APP_MONITOR_TASKHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void Robot_TASK(void const * argument);
void LedTask(void const * argument);
void LidarTask(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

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
  osThreadDef(LED_Task, LedTask, osPriorityNormal, 0, 128);
  LED_TaskHandle = osThreadCreate(osThread(LED_Task), NULL);

  /* definition and creation of ROBOT_TASK */
  osThreadDef(ROBOT_TASK, Robot_TASK, osPriorityHigh, 0, 1024);
  ROBOT_TASKHandle = osThreadCreate(osThread(ROBOT_TASK), NULL);

  osThreadDef(LIDAR_TASK, LidarTask, osPriorityHigh, 0, 512);
  LIDAR_TASKHandle = osThreadCreate(osThread(LIDAR_TASK), NULL);

  osThreadDef(APP_MONITOR_TASK, AppMonitorTask, osPriorityLow, 0, 512);
  APP_MONITOR_TASKHandle = osThreadCreate(osThread(APP_MONITOR_TASK), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

void LedTask(void const * argument)
{
  (void)argument;
  for (;;) {
    /* LED 任务独立运行：里程计等待阶段显示橙色闪烁，正常阶段显示状态动画。 */
    ws2812_task();
    osDelay(1U);
  }
}

/* USER CODE BEGIN Header_Robot_TASK */
/**
* @brief Function implementing the ROBOT_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Robot_TASK */
void Robot_TASK(void const * argument)
{
  /* USER CODE BEGIN Robot_TASK */
  /* 底盘任务启动顺序：清零控制状态 → 初始化坐标点路径 → 周期更新路径和轮速。 */
  mecanum_init();
  mecanum_path_init();
  static TickType_t xLastWakeTime = 0;
    const TickType_t xPeriod = pdMS_TO_TICKS(ROBOT_TASK_PERIOD_MS);  // 每 10 ms 执行一次，频率 100 Hz。

  /* Infinite loop */
  for (;;)
  {
    /* 路径控制输出车体速度目标，底盘更新函数再完成姿态环、逆解和电机下发。 */
    mecanum_path_update();
    mecanum_update(ROBOT_TASK_PERIOD_S);
    // 采用绝对周期延时，降低任务调度抖动。
    vTaskDelayUntil(&xLastWakeTime, xPeriod);
	  
  }
  /* USER CODE END Robot_TASK */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
