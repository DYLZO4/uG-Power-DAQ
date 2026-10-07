/**
  ******************************************************************************
  * @file           : mx_freertos_app.c
  * @brief          : FreeRTOS initialization
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the mx_freertos_license.md file
  * in the same directory as the generated code.
  * If no mx_freertos_license.md file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "mx_freertos_app.h"
#include "main.h"
#include "mx_lwip.h"
#include "daq_task.h"
#include "mqtt_task.h"

/* Private define ------------------------------------------------------------*/
#define DAQTask_stack_size  1024U   /* local edit (was 512): DAQ processing + snapshot */
#define MQTTTask_stack_size  1024U

/* Private typedef -----------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/*-------------------- Tasks definition --------------------------------------*/
/* Definitions for DAQTask */
static TaskHandle_t DAQTask_Handle;
/* Definitions for MQTTTask */
static TaskHandle_t MQTTTask_Handle;

/* Private functions prototype -----------------------------------------------*/
/* Tasks entry function ------------------------------------------------------*/
static void StartDAQTask(void *pvParameters);
static void StartMQTTTask(void *pvParameters);

/**
  * @brief Initializes FreeRTOS kernel objects.
  * @param None
  * @retval int32_t Returns 0 on success, -1 on failure.
  */
int32_t app_synctasks_init (void)
{
  BaseType_t ret;

  /* Local edit: DAQ queues and packet pool must exist before the DAQ/MQTT tasks run */
  if (!daq_pipeline_init())
  {
      return -1;
  }

  /* DAQTask creation-------------------------------------*/
  ret = xTaskCreate(StartDAQTask, "DAQTask", DAQTask_stack_size,
                    (void*) NULL, 26, &DAQTask_Handle);   /* local edit, see lwipopts_user.h */

  if (ret != pdPASS)
  {
      return -1;
  }

  /* MQTTTask creation-------------------------------------*/
  ret = xTaskCreate(StartMQTTTask, "MQTTTask", MQTTTask_stack_size,
                    (void*) NULL, 8, &MQTTTask_Handle);   /* local edit */

  if (ret != pdPASS)
  {
      return -1;
  }

  /* Local edit: once-a-second DAQ/network counters on the UART, lowest priority */
  ret = xTaskCreate(daq_debug_task_run, "DAQStats", 512, NULL, 1, NULL);
  if (ret != pdPASS)
  {
      return -1;
  }

  return 0;
}

/* Tasks entry function ------------------------------------------------------*/
/**
  * @brief Function implementing the DAQTask thread.
  * @param pvParameters: A pointer to the parameters passed to the task.
  * @retval None
  */
static void StartDAQTask(void *pvParameters)
{
  daq_task_run(pvParameters);
}

/**
  * @brief Function implementing the MQTTTask thread.
  * @param pvParameters: A pointer to the parameters passed to the task.
  * @retval None
  */
static void StartMQTTTask(void *pvParameters)
{
  mqtt_task_run(pvParameters);
}

