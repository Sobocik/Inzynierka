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
#include "tower_control.h"
#include "tim.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TELEMETRY_PERIOD_MS TELEMETRY_INTERVAL_MS
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static osThreadId_t tfminiTaskHandle;
static osThreadId_t c4001TaskHandle;
static osThreadId_t towerTaskHandle;
/* USART2 has a single owner: this lower-priority telemetry task. */
static uint32_t telemetry_tx_errors;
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
static const osThreadAttr_t towerTask_attributes = {
  .name = "TowerTask",
  .stack_size = 512 * 4,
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
static void TelemetryWrite(const char *buffer, size_t length);
static void TelemetryEvent(const TowerControl_Event_t *event);
static const char *MappingPhaseName(unsigned phase);
static const char *VerifySourceName(unsigned source);
static void FormatSignedTenths(char *buffer, size_t size, int16_t value);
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
  if (!TFMini_Create() || !C4001_Create() || !TowerControl_Create()) {
    Error_Handler();
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  tfminiTaskHandle = osThreadNew(TFMini_Task, &huart1, &tfminiTask_attributes);
  c4001TaskHandle = osThreadNew(C4001_Task, &huart4, &c4001Task_attributes);
  towerTaskHandle = osThreadNew(TowerControl_Task, &htim4, &towerTask_attributes);
  if (defaultTaskHandle == NULL || tfminiTaskHandle == NULL ||
      c4001TaskHandle == NULL || towerTaskHandle == NULL) {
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
  /* At 115200 baud these bounded lines occupy at most about 70 and 45 ms
   * of wire time. Each periodic component is emitted only once per second. */
  static char uart_buf[800];
  static char tracking_buf[512];
  static const char banner[] =
      "\r\n--- RTOS: TFminiTask + C4001Task + TowerTask + telemetria ---\r\n";
  TelemetryWrite(banner, sizeof(banner) - 1U);
  uint32_t last_summary_ms = HAL_GetTick() - TELEMETRY_PERIOD_MS;

  for (;;) {
    /* A queued event wakes diagnostics immediately. Waiting happens only here,
     * never in TowerTask; summaries retain their independent one-second clock. */
    uint32_t elapsed_ms = HAL_GetTick() - last_summary_ms;
    uint32_t wait_ms = elapsed_ms < TELEMETRY_PERIOD_MS ?
        TELEMETRY_PERIOD_MS - elapsed_ms : 0U;
    TowerControl_Event_t event;
    if (TowerControl_WaitEvent(&event, wait_ms)) TelemetryEvent(&event);
    uint32_t summary_ms = HAL_GetTick();
    elapsed_ms = summary_ms - last_summary_ms;
    if (elapsed_ms < TELEMETRY_PERIOD_MS) continue;
    last_summary_ms += (elapsed_ms / TELEMETRY_PERIOD_MS) * TELEMETRY_PERIOD_MS;

    TFMini_Data_t lidar;
    C4001_Data_t radar;
    (void)TFMini_GetData(&lidar);
    (void)C4001_GetData(&radar);
    TowerControl_State_t tower = {0};
    (void)TowerControl_GetState(&tower);
    const char *system_status = tower.actuator_fault ? "ACTUATOR_FAULT" :
        tower.started ? TowerControl_StateName(tower.state) : "START";
    uint32_t now_ms = HAL_GetTick();
    uint32_t lidar_age = lidar.has_sample ? now_ms - lidar.received_ms : 0U;
    uint32_t radar_age = radar.has_sample ? now_ms - radar.received_ms : 0U;
    const char *lidar_status = MeasurementStatus(lidar.has_sample,
        lidar.measurement.valid, lidar_age, TFMINI_STALE_MS);
    const char *radar_status = MeasurementStatus(radar.has_sample, true,
        radar_age, C4001_STALE_MS);
    int32_t radial_speed = radar.measurement.speed_cms;
    bool radar_motion = radar.has_sample && radar_age <= C4001_STALE_MS &&
        radar.measurement.target_detected && radar.measurement.speed_valid &&
        (radial_speed < 0 ? -radial_speed : radial_speed) > (int32_t)RADAR_MOTION_MIN_CMS;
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

    unsigned coverage_tenths = (unsigned)((uint32_t)tower.system.background_points * 1000U /
                                          BACKGROUND_BINS);
    int len = snprintf(uart_buf, sizeof(uart_buf),
        "[LiDAR] Dyst:%u cm S:%u %s age:%lu ms "
        "(OK:%lu BAD:%lu RX_B:%lu DROP_B:%lu MB_SKIP:%lu WIRE_LOST:NA ERR:%lu REARM:%lu) | "
        "[RADAR] Obiekt:%u Dyst:%s cm Predk:%s cm/s Ruch:%u %s age:%lu ms "
        "(OK:%lu BAD:%lu RX_B:%lu DROP_B:%lu MB_SKIP:%lu WIRE_LOST:NA ERR:%lu REARM:%lu CFG:%lu) | "
        "[SYS] Stan:%s MAP:%s BG:%u/181 COVER:%u.%u%% READY:%u HERE:%u BG_CM:%u CONF:%u FAULT:%u "
        "VERIFY:%s VERIFY_N:%lu SRC:%s | "
        "[PAN] PWM:%u us Kat_zad:%u.%u deg SCAN_DIR:%s TILT:%u.%u EN:%u\r\n",
        (unsigned)lidar.measurement.distance_cm, (unsigned)lidar.measurement.strength,
        lidar_status, (unsigned long)lidar_age,
        (unsigned long)lidar.frames_ok, (unsigned long)lidar.frames_bad,
        (unsigned long)lidar.rx.raw_bytes, (unsigned long)lidar.rx.dropped_bytes,
        (unsigned long)tower.lidar_mailbox_skips,
        (unsigned long)lidar.rx.uart_errors, (unsigned long)lidar.rx.restart_errors,
        (unsigned)radar.measurement.target_detected, radar_distance, radar_speed, (unsigned)radar_motion,
        radar_status, (unsigned long)radar_age,
        (unsigned long)radar.frames_ok, (unsigned long)radar.frames_bad,
        (unsigned long)radar.rx.raw_bytes, (unsigned long)radar.rx.dropped_bytes,
        (unsigned long)tower.radar_mailbox_skips,
        (unsigned long)radar.rx.uart_errors, (unsigned long)radar.rx.restart_errors,
        (unsigned long)radar.config_errors,
        system_status, MappingPhaseName(tower.system.map_phase),
        (unsigned)tower.system.background_points, coverage_tenths / 10U, coverage_tenths % 10U,
        (unsigned)tower.system.background_ready,
        (unsigned)tower.system.background_here_valid,
        (unsigned)tower.system.background_here_distance_cm,
        (unsigned)tower.system.background_confidence, (unsigned)tower.system.sensor_faults,
        SystemFsm_ClassificationName(tower.system.classification),
        (unsigned long)tower.system.verify_results, VerifySourceName(tower.system.verify_trigger),
        (unsigned)tower.pulse_us,
        (unsigned)(tower.angle_tenths / 10U), (unsigned)(tower.angle_tenths % 10U),
        TowerControl_ScanPhaseName(tower.scan_phase),
        (unsigned)(tower.system.tilt_tenths / 10U), (unsigned)(tower.system.tilt_tenths % 10U),
        (unsigned)TILT_ENABLE);

    if (len > 0) {
      size_t tx_length = (size_t)len < sizeof(uart_buf) ?
                         (size_t)len : sizeof(uart_buf) - 1U;
      TelemetryWrite(uart_buf, tx_length);
    }
    char estimate_angle[16] = "---", estimate_speed[16] = "---";
    if (tower.system.estimate_valid) {
      FormatSignedTenths(estimate_angle, sizeof(estimate_angle), tower.system.estimated_angle_tenths);
      FormatSignedTenths(estimate_speed, sizeof(estimate_speed), tower.system.estimated_speed_tenths_s);
    }
    len = snprintf(tracking_buf, sizeof(tracking_buf),
        "[TRACKING] CAND:%u CAND_ANG:%u.%u TARGET:%u ANG:%u.%u DIST:%u RANGE:%u ASSOC:%u@%lu "
        "KF_VALID:%u KF_ANGLE:%s KF_OMEGA:%s deg/s PRED:%u.%u EST_SD:%u.%u PRED_SD:%u.%u | "
        "[DIAG] EVT_DROP:%lu TX_ERR:%lu PWM_ERR:%lu CONTROL_MAX_GAP_MS:%lu LATE_TICKS:%lu\r\n",
        (unsigned)tower.system.candidate_valid,
        (unsigned)(tower.system.candidate_angle_tenths / 10U),
        (unsigned)(tower.system.candidate_angle_tenths % 10U), (unsigned)tower.system.target_valid,
        (unsigned)(tower.system.target_tenths / 10U), (unsigned)(tower.system.target_tenths % 10U),
        (unsigned)tower.system.target_distance_cm, (unsigned)tower.system.search_range_tenths,
        (unsigned)tower.system.lidar_orientation_valid, (unsigned long)tower.system.associated_lidar_ms,
        (unsigned)tower.system.estimate_valid, estimate_angle, estimate_speed,
        (unsigned)(tower.system.predicted_angle_tenths / 10U),
        (unsigned)(tower.system.predicted_angle_tenths % 10U),
        (unsigned)(tower.system.estimate_stddev_tenths / 10U),
        (unsigned)(tower.system.estimate_stddev_tenths % 10U),
        (unsigned)(tower.system.prediction_stddev_tenths / 10U),
        (unsigned)(tower.system.prediction_stddev_tenths % 10U),
        (unsigned long)tower.diagnostic_drops, (unsigned long)telemetry_tx_errors,
        (unsigned long)tower.pwm_errors, (unsigned long)tower.control_max_gap_ms,
        (unsigned long)tower.control_late_ticks);
    if (len > 0) {
      size_t tx_length = (size_t)len < sizeof(tracking_buf) ? (size_t)len : sizeof(tracking_buf) - 1U;
      TelemetryWrite(tracking_buf, tx_length);
    }
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static const char *MappingPhaseName(unsigned phase)
{
  switch (phase) {
  case MAP_POSITIONING: return "POSITIONING_TO_0";
  case MAP_FIRST_SWEEP: return "FIRST_0_TO_180";
  case MAP_SECOND_SWEEP: return "SECOND_180_TO_0";
  case MAP_FROZEN: return "FROZEN";
  default: return "UNKNOWN";
  }
}

static const char *VerifySourceName(unsigned source)
{
  switch (source & (VERIFY_SOURCE_LIDAR | VERIFY_SOURCE_RADAR)) {
  case VERIFY_SOURCE_LIDAR: return "LIDAR";
  case VERIFY_SOURCE_RADAR: return "RADAR";
  case VERIFY_SOURCE_LIDAR | VERIFY_SOURCE_RADAR: return "LIDAR+RADAR";
  default: return "NONE";
  }
}

static void FormatSignedTenths(char *buffer, size_t size, int16_t value)
{
  /* Sign is printed separately so -0.5 does not become 0.5 after integer division. */
  int32_t widened = value;
  uint32_t magnitude = (uint32_t)(widened < 0 ? -widened : widened);
  (void)snprintf(buffer, size, "%s%lu.%lu", widened < 0 ? "-" : "",
                 (unsigned long)(magnitude / 10U), (unsigned long)(magnitude % 10U));
}

static void TelemetryWrite(const char *buffer, size_t length)
{
  /* USART2 is exclusively owned by defaultTask; UART waits cannot block PWM
   * or either sensor task, all of which run at a higher task priority. */
  if (HAL_UART_Transmit(&huart2, (const uint8_t *)buffer, (uint16_t)length, 100) != HAL_OK)
    telemetry_tx_errors++;
}

static void TelemetryEvent(const TowerControl_Event_t *event)
{
  static char buffer[320];
  const SystemStatus *status = &event->system;
  int length = 0;
  switch (event->kind) {
  case TOWER_EVENT_START:
    length = snprintf(buffer, sizeof(buffer),
        "[FSM] t=%lu seq=%lu START STATE=%s MAP=%s PWM_ENABLED=%lu\r\n",
        (unsigned long)event->at_ms, (unsigned long)event->sequence,
        SystemFsm_StateName(status->state), MappingPhaseName(status->map_phase),
        (unsigned long)event->detail);
    break;
  case TOWER_EVENT_STATE:
    length = snprintf(buffer, sizeof(buffer),
        "[FSM] t=%lu seq=%lu %s -> %s PREVIOUS_MS=%lu PAN=%u.%u TILT=%u.%u SRC=%s%s\r\n",
        (unsigned long)event->at_ms, (unsigned long)event->sequence,
        SystemFsm_StateName(event->previous_state), SystemFsm_StateName(status->state),
        (unsigned long)event->previous_state_ms,
        (unsigned)(status->pan_tenths / 10U), (unsigned)(status->pan_tenths % 10U),
        (unsigned)(status->tilt_tenths / 10U), (unsigned)(status->tilt_tenths % 10U),
        VerifySourceName(status->verify_trigger),
        event->previous_state == SYSTEM_TRACK && status->state == SYSTEM_LOST ? " TARGET_LOST" :
        event->previous_state == SYSTEM_LOST && status->state == SYSTEM_TRACK ? " TARGET_RECOVERED" : "");
    break;
  case TOWER_EVENT_VERIFY:
    length = snprintf(buffer, sizeof(buffer),
        "[VERIFY] t=%lu seq=%lu TRIGGER=%s RESULT=%s N=%lu PAN=%u.%u\r\n",
        (unsigned long)event->at_ms, (unsigned long)event->sequence,
        VerifySourceName(status->verify_trigger),
        SystemFsm_ClassificationName(status->classification), (unsigned long)event->detail,
        (unsigned)(status->pan_tenths / 10U), (unsigned)(status->pan_tenths % 10U));
    break;
  case TOWER_EVENT_CANDIDATE:
    length = snprintf(buffer, sizeof(buffer),
        "[CANDIDATE] t=%lu seq=%lu STATE=%s VALID=%u ANGLE=%u.%u\r\n",
        (unsigned long)event->at_ms, (unsigned long)event->sequence,
        SystemFsm_StateName(status->state), (unsigned)status->candidate_valid,
        (unsigned)(status->candidate_angle_tenths / 10U),
        (unsigned)(status->candidate_angle_tenths % 10U));
    break;
  case TOWER_EVENT_TARGET:
    length = snprintf(buffer, sizeof(buffer),
        "[TARGET] t=%lu seq=%lu STATE=%s CONFIRMED=%u ANGLE=%u.%u DIST=%u cm\r\n",
        (unsigned long)event->at_ms, (unsigned long)event->sequence,
        SystemFsm_StateName(status->state), (unsigned)status->target_valid,
        (unsigned)(status->target_tenths / 10U), (unsigned)(status->target_tenths % 10U),
        (unsigned)status->target_distance_cm);
    break;
  case TOWER_EVENT_MAP:
    length = snprintf(buffer, sizeof(buffer),
        "[MAPPING] t=%lu seq=%lu PHASE=%s CONFIRMED=%u/181 COVERAGE=%u.%u%% READY=%u\r\n",
        (unsigned long)event->at_ms, (unsigned long)event->sequence,
        MappingPhaseName(status->map_phase), (unsigned)status->background_points,
        (unsigned)((uint32_t)status->background_points * 1000U / BACKGROUND_BINS) / 10U,
        (unsigned)((uint32_t)status->background_points * 1000U / BACKGROUND_BINS) % 10U,
        (unsigned)status->background_ready);
    break;
  case TOWER_EVENT_ACTUATOR_FAULT:
    length = snprintf(buffer, sizeof(buffer),
        "[ACTUATOR] t=%lu seq=%lu FAULT=1 PWM_ERRORS=%lu LATCHED_UNTIL_RESET=1\r\n",
        (unsigned long)event->at_ms, (unsigned long)event->sequence,
        (unsigned long)event->detail);
    break;
  default:
    break;
  }
  if (length > 0) {
    size_t tx_length = (size_t)length < sizeof(buffer) ? (size_t)length : sizeof(buffer) - 1U;
    TelemetryWrite(buffer, tx_length);
  }
}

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

