#include "tower_control.h"
#include "pan_servo.h"
#include "motion_history.h"
#include "tfmini.h"
#include "c4001.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

static QueueHandle_t state_queue, event_queue, remap_queue;
static StaticQueue_t state_control, event_control, remap_control;
static uint8_t state_storage[sizeof(TowerControl_State_t)];
static uint8_t event_storage[TOWER_EVENT_QUEUE_CAPACITY * sizeof(TowerControl_Event_t)];
static uint8_t remap_storage[sizeof(uint8_t)];
static uint32_t event_sequence, event_drops;
static bool output_active;
/* The large map and history stay outside task stacks. Only TowerTask writes FSM. */
static SystemFsm controller;
static MotionHistory history;

static void PublishEvent(TowerControl_EventKind_t kind, const SystemStatus *status,
                         uint32_t now, SystemState previous_state,
                         uint32_t previous_state_ms, uint32_t detail)
{
    TowerControl_Event_t event = {.kind = kind, .sequence = ++event_sequence,
        .at_ms = now, .previous_state_ms = previous_state_ms,
        .previous_state = previous_state, .detail = detail, .system = *status};
    /* UART throughput must never introduce back-pressure into the control loop. */
    if (xQueueSend(event_queue, &event, 0) != pdPASS) event_drops++;
}

static void PublishChanges(const SystemStatus *before, const SystemStatus *after,
                           uint32_t now, uint32_t *state_entered_ms)
{
    /* A retry may produce UNKNOWN without changing state: use the result counter. */
    if (before->verify_results != after->verify_results)
        PublishEvent(TOWER_EVENT_VERIFY, after, now, before->state, 0U, after->verify_results);
    if (before->state != after->state) {
        PublishEvent(TOWER_EVENT_STATE, after, now, before->state,
                     now - *state_entered_ms, 0U);
        *state_entered_ms = now;
    }
    if (before->target_valid != after->target_valid)
        PublishEvent(TOWER_EVENT_TARGET, after, now, before->state, 0U, 0U);
    if (before->map_phase != after->map_phase ||
        before->background_ready != after->background_ready)
        PublishEvent(TOWER_EVENT_MAP, after, now, before->state, 0U, 0U);
}

static void CountMailboxSkips(uint32_t current, uint32_t *previous,
                              bool *have_counter, uint32_t *skips)
{
    if (*have_counter) {
        uint32_t difference = current - *previous;
        if (difference > 1U) *skips += difference - 1U;
    }
    *have_counter = true;
    *previous = current;
}

static void SetOutputActive(bool active)
{
    taskENTER_CRITICAL();
    output_active = active;
    taskEXIT_CRITICAL();
}

bool TowerControl_Create(void)
{
    state_queue = xQueueCreateStatic(1, sizeof(TowerControl_State_t), state_storage, &state_control);
    event_queue = xQueueCreateStatic(TOWER_EVENT_QUEUE_CAPACITY, sizeof(TowerControl_Event_t),
                                    event_storage, &event_control);
    remap_queue = xQueueCreateStatic(1, sizeof(uint8_t), remap_storage, &remap_control);
    if (!state_queue || !event_queue || !remap_queue) return false;
    event_sequence = 0U; event_drops = 0U;
    output_active = false;
    history = (MotionHistory){0};
    const TowerControl_State_t initial = {.state = SYSTEM_SCAN,
        .scan_phase = TOWER_SCAN_POSITIONING_START, .pulse_us = PAN_PWM_CENTER_US};
    return xQueueOverwrite(state_queue, &initial) == pdPASS;
}

bool TowerControl_GetOrientation(uint32_t measurement_ms, uint16_t *pan, uint16_t *tilt)
{
    if (!pan || !tilt) return false;
    /* Estimated command orientation, not encoder feedback. Includes PWM preload
     * and configurable mechanical response delay. Fault-disabled outputs have no
     * trustworthy orientation even if old command history still exists. */
    uint32_t command_ms = measurement_ms - SERVO_LAG_MS - CONTROL_PERIOD_MS;
    taskENTER_CRITICAL();
    bool found = output_active && MotionHistory_Get(&history, command_ms, pan, tilt);
    taskEXIT_CRITICAL();
    return found;
}

void TowerControl_Task(void *argument)
{
    TIM_HandleTypeDef *timer = argument;
    SystemFsm_Init(&controller, HAL_GetTick());
    bool actuator_fault = !PanTilt_Start(timer);
    uint32_t pwm_errors = actuator_fault ? 1U : 0U;
    SetOutputActive(!actuator_fault);
    uint32_t state_entered_ms = HAL_GetTick();
    PublishEvent(TOWER_EVENT_START, &controller.status, state_entered_ms,
                 controller.status.state, 0U, actuator_fault ? 0U : 1U);
    if (actuator_fault) {
        PanTilt_Stop(timer);
        PublishEvent(TOWER_EVENT_ACTUATOR_FAULT, &controller.status, state_entered_ms,
                     controller.status.state, 0U, pwm_errors);
    }

    uint32_t lidar_frames = 0U, radar_frames = 0U;
    uint32_t previous_control_ms = HAL_GetTick(), control_max_gap_ms = 0U, control_late_ticks = 0U;
    uint32_t lidar_skips = 0U, radar_skips = 0U, radar_orientation_frame = 0U;
    bool have_lidar_counter = false, have_radar_counter = false;
    bool have_radar_orientation = false, radar_orientation_valid = false;
    uint16_t radar_pan = 0U, radar_tilt = 0U;
    uint16_t pulse = PAN_PWM_CENTER_US;
    TickType_t next_wake = xTaskGetTickCount();

    for (;;) {
        TFMini_Data_t lidar;
        C4001_Data_t radar;
        TFMini_GetData(&lidar); C4001_GetData(&radar);
        if (lidar.has_sample)
            CountMailboxSkips(lidar.frames_ok, &lidar_frames, &have_lidar_counter, &lidar_skips);
        if (radar.has_sample) {
            CountMailboxSkips(radar.frames_ok, &radar_frames, &have_radar_counter, &radar_skips);
            if (!have_radar_orientation || radar_orientation_frame != radar.frames_ok) {
                radar_orientation_valid = TowerControl_GetOrientation(
                    radar.received_ms - RADAR_TRANSPORT_DELAY_MS, &radar_pan, &radar_tilt);
                radar_orientation_frame = radar.frames_ok;
                have_radar_orientation = true;
            }
        }
        SystemInputs inputs = {
            .lidar = {.received_ms = lidar.received_ms, .measurement_ms = lidar.measurement_ms,
                .has_sample = lidar.has_sample, .valid = lidar.measurement.valid,
                .orientation_valid = lidar.orientation_valid, .angle_tenths = lidar.pan_angle_tenths,
                .tilt_tenths = lidar.tilt_angle_tenths,
                .distance_cm = lidar.measurement.distance_cm},
            .radar = {.received_ms = radar.received_ms, .has_sample = radar.has_sample,
                .present = radar.measurement.target_detected != 0U,
                .distance_valid = radar.measurement.distance_valid,
                .speed_valid = radar.measurement.speed_valid,
                .orientation_valid = radar_orientation_valid, .angle_tenths = radar_pan,
                .distance_cm = radar.measurement.distance_cm, .speed_cms = radar.measurement.speed_cms},
        };
        uint32_t now = HAL_GetTick();
        uint32_t control_gap_ms = now - previous_control_ms;
        previous_control_ms = now;
        if (control_gap_ms > control_max_gap_ms) control_max_gap_ms = control_gap_ms;
        /* Count real control-loop intervals, not UART printing intervals. The
         * configurable allowance covers the chosen tick/clock quantization. */
        if (control_gap_ms > CONTROL_PERIOD_MS + CONTROL_LATE_ALLOWANCE_MS) control_late_ticks++;
        if (!actuator_fault) {
            SystemStatus before = controller.status;
            uint8_t request;
            if (xQueueReceive(remap_queue, &request, 0) == pdPASS)
                SystemFsm_RequestBackgroundRemap(&controller);
            SystemFsm_Update(&controller, &inputs, now);
            bool exact_scan = controller.status.state == SYSTEM_SCAN && !controller.resume_pending &&
                !controller.scan.paused;
            pulse = exact_scan ? controller.scan.pulse_us :
                PanServo_AngleTenthsToPulse(controller.status.pan_tenths);
            bool pwm_ok = PanServo_WritePulseUs(timer, pulse);
#if TILT_ENABLE
            pwm_ok = pwm_ok && TiltServo_WritePulseUs(timer,
                TiltServo_AngleTenthsToPulse(controller.status.tilt_tenths));
#endif
            if (!pwm_ok) {
                /* Latch until reset; never advance the FSM against disabled PWM,
                 * never disable sensor/telemetry tasks through Error_Handler. */
                actuator_fault = true; pwm_errors++;
                SetOutputActive(false);
                PanTilt_Stop(timer);
                PublishEvent(TOWER_EVENT_ACTUATOR_FAULT, &controller.status, now,
                             before.state, 0U, pwm_errors);
            } else {
                taskENTER_CRITICAL();
                MotionHistory_Record(&history, now, controller.status.pan_tenths,
                                     controller.status.tilt_tenths);
                taskEXIT_CRITICAL();
                PublishChanges(&before, &controller.status, now, &state_entered_ms);
            }
        }
        TowerControl_State_t output = {.state = controller.status.state,
            .scan_phase = controller.scan.phase, .pulse_us = pulse,
            .started = !actuator_fault, .actuator_fault = actuator_fault,
            .pwm_errors = pwm_errors, .diagnostic_drops = event_drops,
            .control_max_gap_ms = control_max_gap_ms, .control_late_ticks = control_late_ticks,
            .lidar_mailbox_skips = lidar_skips, .radar_mailbox_skips = radar_skips,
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

bool TowerControl_RequestBackgroundRemap(void)
{
    const uint8_t request = 1U;
    return remap_queue != NULL && xQueueOverwrite(remap_queue, &request) == pdPASS;
}

bool TowerControl_WaitEvent(TowerControl_Event_t *event, uint32_t timeout_ms)
{
    if (!event || !event_queue) return false;
    return xQueueReceive(event_queue, event, pdMS_TO_TICKS(timeout_ms)) == pdPASS;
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
