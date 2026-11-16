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
#include <stdio.h>
#include "usart.h"
#include "gpio.h"
#include "tfmini.h"
#include "c4001.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "pan_servo.h"
#include "tim.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TELEMETRY_PERIOD_MS 1000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static osThreadId_t tfminiTaskHandle;
static osThreadId_t c4001TaskHandle;
static osThreadId_t panServoTaskHandle;
static const osThreadAttr_t tfminiTask_attributes = {
  .name = "TFminiTask",
  .stack_size = 512 * 4,
  .priority = osPriorityNormal,
};
static const osThreadAttr_t c4001Task_attributes = {
  .name = "C4001Task",
  .stack_size = 512 * 4,
  .priority = osPriorityNormal,
};
static const osThreadAttr_t panServoTask_attributes = {
  .name = "PanServoTask",
  .stack_size = 256 * 4,
  .priority = osPriorityNormal,
};
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static const char *MeasurementStatus(bool has_sample, bool valid, uint32_t age_ms,
                                     uint32_t stale_ms);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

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
  /* Static RX queues and one-sample mailboxes must exist before UART RX starts. */
  if (!TFMini_Create() || !C4001_Create() || !PanServo_Create()) {
    Error_Handler();
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  tfminiTaskHandle = osThreadNew(TFMini_Task, &huart1, &tfminiTask_attributes);
  c4001TaskHandle = osThreadNew(C4001_Task, &huart4, &c4001Task_attributes);
  panServoTaskHandle = osThreadNew(PanServo_Task, &htim4, &panServoTask_attributes);
  if (defaultTaskHandle == NULL || tfminiTaskHandle == NULL ||
      c4001TaskHandle == NULL || panServoTaskHandle == NULL) {
    Error_Handler();
  }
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
  (void)argument;
  static char uart_buf[512];
  static const char banner[] =
      "\r\n--- RTOS: TFminiTask + C4001Task + PanServoTask + telemetria ---\r\n";
  (void)HAL_UART_Transmit(&huart2, (const uint8_t *)banner, sizeof(banner) - 1U, 100);
  TickType_t next_wake = xTaskGetTickCount();

  for (;;) {
    TFMini_Data_t lidar;
    C4001_Data_t radar;
    (void)TFMini_GetData(&lidar);
    (void)C4001_GetData(&radar);
    PanServo_State_t pan = {0};
    (void)PanServo_GetState(&pan);
    const char *pan_status = !pan.started ? "START" :
        pan.mode == PAN_SERVO_MODE_MANUAL ? (pan.moving ? "RECZNY_RUCH" : "RECZNY_HOLD") :
        !pan.input_valid ? "BRAK_TFMINI" :
        pan.moving ? "TFMINI_RUCH" : "TFMINI_HOLD";
    uint32_t now_ms = HAL_GetTick();
    uint32_t lidar_age = lidar.has_sample ? now_ms - lidar.received_ms : 0U;
    uint32_t radar_age = radar.has_sample ? now_ms - radar.received_ms : 0U;
    const char *lidar_status = MeasurementStatus(lidar.has_sample,
        lidar.measurement.valid, lidar_age, TFMINI_STALE_MS);
    const char *radar_status = MeasurementStatus(radar.has_sample, true,
        radar_age, C4001_STALE_MS);
    if (radar.has_sample && radar_age <= C4001_STALE_MS) {
      if (!radar.measurement.target_detected) {
        radar_status = "BRAK_OBIEKTU";
      } else if (!radar.measurement.distance_valid) {
        radar_status = "TYLKO_OBECNOSC";
      }
    }

    char radar_distance[12] = "---";
    char radar_speed[12] = "---";
    if (radar.has_sample && radar.measurement.distance_valid) {
      (void)snprintf(radar_distance, sizeof(radar_distance), "%u",
                     (unsigned)radar.measurement.distance_cm);
    }
    if (radar.has_sample && radar.measurement.speed_valid) {
      (void)snprintf(radar_speed, sizeof(radar_speed), "%d",
                     (int)radar.measurement.speed_cms);
    }

    int len = snprintf(uart_buf, sizeof(uart_buf),
        "[LiDAR] Dyst:%u cm S:%u %s age:%lu ms "
        "(OK:%lu BAD:%lu RX:%lu DROP:%lu ERR:%lu REARM:%lu) | "
        "[RADAR] Obiekt:%u Dyst:%s cm Predk:%s cm/s %s age:%lu ms "
        "(OK:%lu BAD:%lu RX:%lu DROP:%lu ERR:%lu REARM:%lu) | "
        "[PAN] PWM:%u us Cel:%u us TF:%u cm %s\r\n",
        (unsigned)lidar.measurement.distance_cm, (unsigned)lidar.measurement.strength,
        lidar_status, (unsigned long)lidar_age,
        (unsigned long)lidar.frames_ok, (unsigned long)lidar.frames_bad,
        (unsigned long)lidar.rx.raw_bytes, (unsigned long)lidar.rx.dropped_bytes,
        (unsigned long)lidar.rx.uart_errors, (unsigned long)lidar.rx.restart_errors,
        (unsigned)radar.measurement.target_detected, radar_distance, radar_speed,
        radar_status, (unsigned long)radar_age,
        (unsigned long)radar.frames_ok, (unsigned long)radar.frames_bad,
        (unsigned long)radar.rx.raw_bytes, (unsigned long)radar.rx.dropped_bytes,
        (unsigned long)radar.rx.uart_errors, (unsigned long)radar.rx.restart_errors,
        (unsigned)pan.pulse_us, (unsigned)pan.target_us,
        (unsigned)pan.distance_cm, pan_status);

    if (len > 0) {
      size_t tx_length = (size_t)len < sizeof(uart_buf) ?
                         (size_t)len : sizeof(uart_buf) - 1U;
      (void)HAL_UART_Transmit(&huart2, (const uint8_t *)uart_buf,
                              (uint16_t)tx_length, 100);
    }
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static const char *MeasurementStatus(bool has_sample, bool valid, uint32_t age_ms,
                                     uint32_t stale_ms)
{
  if (!has_sample) {
    return "BRAK_DANYCH";
  }
  if (age_ms > stale_ms) {
    return "NIEAKTUALNY";
  }
  return valid ? "OK" : "NIEWAZNY";
}
/* USER CODE END Application */

