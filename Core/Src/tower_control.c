#include "tower_control.h"
#include "pan_servo.h"
#include "motion_history.h"
#include "tfmini.h"
#include "c4001.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

static QueueHandle_t state_queue;
static StaticQueue_t state_control;
static uint8_t state_storage[sizeof(TowerControl_State_t)];
/* The large map and history stay outside task stacks. Only TowerTask writes FSM. */
static SystemFsm controller;
static MotionHistory history;

bool TowerControl_Create(void)
{
    state_queue = xQueueCreateStatic(1, sizeof(TowerControl_State_t), state_storage, &state_control);
    if (!state_queue) return false;
    const TowerControl_State_t initial = {.state = SYSTEM_SCAN,
        .scan_phase = TOWER_SCAN_POSITIONING_START, .pulse_us = PAN_PWM_CENTER_US};
    return xQueueOverwrite(state_queue, &initial) == pdPASS;
}
bool TowerControl_GetOrientation(uint32_t measurement_ms, uint16_t *pan, uint16_t *tilt)
{
    if (!pan || !tilt) return false;
    /* This is estimated command orientation, not encoder feedback. Includes
     * PWM preload and configurable mechanical response delay. */
    uint32_t command_ms = measurement_ms - SERVO_LAG_MS - CONTROL_PERIOD_MS;
    taskENTER_CRITICAL();
    bool found = MotionHistory_Get(&history, command_ms, pan, tilt);
    taskEXIT_CRITICAL();
    return found;
}
void TowerControl_Task(void *argument)
{
    TIM_HandleTypeDef *timer = argument;
    if (!PanTilt_Start(timer)) Error_Handler();
    SystemFsm_Init(&controller, HAL_GetTick());
    TickType_t next_wake = xTaskGetTickCount();
    for (;;) {
        TFMini_Data_t lidar;
        C4001_Data_t radar;
        TFMini_GetData(&lidar); C4001_GetData(&radar);
        SystemInputs inputs = {
            .lidar = {.received_ms = lidar.received_ms, .measurement_ms = lidar.measurement_ms,
                .has_sample = lidar.has_sample, .valid = lidar.measurement.valid,
                .orientation_valid = lidar.orientation_valid, .angle_tenths = lidar.pan_angle_tenths,
                .distance_cm = lidar.measurement.distance_cm},
            .radar = {.received_ms = radar.received_ms, .has_sample = radar.has_sample,
                .present = radar.measurement.target_detected != 0U,
                .distance_valid = radar.measurement.distance_valid,
                .speed_valid = radar.measurement.speed_valid,
                .distance_cm = radar.measurement.distance_cm, .speed_cms = radar.measurement.speed_cms},
        };
        uint32_t now = HAL_GetTick();
        SystemFsm_Update(&controller, &inputs, now);
        bool exact_scan = controller.status.state == SYSTEM_SCAN && !controller.resume_pending &&
            !controller.scan.paused;
        uint16_t pulse = exact_scan ? controller.scan.pulse_us :
            PanServo_AngleTenthsToPulse(controller.status.pan_tenths);
        if (!PanServo_WritePulseUs(timer, pulse)) Error_Handler();
        taskENTER_CRITICAL();
        MotionHistory_Record(&history, now, controller.status.pan_tenths, controller.status.tilt_tenths);
        taskEXIT_CRITICAL();
        TowerControl_State_t output = {.state = controller.status.state,
            .scan_phase = controller.scan.phase, .pulse_us = pulse, .started = true,
            .angle_tenths = controller.status.pan_tenths, .system = controller.status,
            .target_us = controller.scan.phase == TOWER_SCAN_FORWARD ? PAN_PWM_MAX_US : PAN_PWM_MIN_US};
        xQueueOverwrite(state_queue, &output);
        vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}
bool TowerControl_GetState(TowerControl_State_t *state)
{
    if (!state) return false;
    *state = (TowerControl_State_t){0};
    return state_queue && xQueuePeek(state_queue, state, 0) == pdPASS;
}
const char *TowerControl_StateName(SystemState state) { return SystemFsm_StateName(state); }
const char *TowerControl_ScanPhaseName(TowerControl_ScanPhase_t phase)
{
    switch (phase) {
    case TOWER_SCAN_POSITIONING_START: return "DOJAZD_DO_0";
    case TOWER_SCAN_FORWARD: return "0->180";
    case TOWER_SCAN_BACKWARD: return "180->0";
    default: return "UNKNOWN";
    }
}
