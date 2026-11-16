#include "pan_servo.h"
#include "main.h"
#include "tfmini.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

_Static_assert(PAN_SERVO_MIN_US < PAN_SERVO_CENTER_US &&
               PAN_SERVO_CENTER_US < PAN_SERVO_MAX_US,
               "PAN: MIN < CENTER < MAX is required");
_Static_assert(PAN_SERVO_MAX_US < 20000U,
               "PAN pulse must be shorter than the PWM period");
_Static_assert(PAN_SERVO_STEP_US > 0U &&
               PAN_SERVO_STEP_US <= PAN_SERVO_MAX_US - PAN_SERVO_MIN_US,
               "PAN: invalid ramp step");
_Static_assert(pdMS_TO_TICKS(PAN_SERVO_UPDATE_MS) > 0U,
               "PAN update interval must be at least one RTOS tick");
_Static_assert(PAN_SERVO_DISTANCE_NEAR_CM < PAN_SERVO_DISTANCE_FAR_CM &&
               PAN_SERVO_DISTANCE_FAR_CM <= UINT16_MAX,
               "PAN: invalid distance mapping range");
_Static_assert(PAN_SERVO_TARGET_DEADBAND_US <=
               PAN_SERVO_MAX_US - PAN_SERVO_MIN_US,
               "PAN: target deadband exceeds the pulse range");
_Static_assert(PAN_SERVO_DISTANCE_REVERSED == 0 || PAN_SERVO_DISTANCE_REVERSED == 1,
               "PAN: distance direction must be 0 or 1");

typedef struct {
    PanServo_Mode_t mode;
    uint16_t target_us;
} PanServo_Command_t;

static QueueHandle_t target_queue;
static StaticQueue_t target_control;
static uint8_t target_storage[sizeof(PanServo_Command_t)];
static QueueHandle_t state_queue;
static StaticQueue_t state_control;
static uint8_t state_storage[sizeof(PanServo_State_t)];

bool PanServo_Create(void)
{
    target_queue = xQueueCreateStatic(1, sizeof(PanServo_Command_t), target_storage,
                                      &target_control);
    state_queue = xQueueCreateStatic(1, sizeof(PanServo_State_t), state_storage,
                                     &state_control);
    if (target_queue == NULL || state_queue == NULL) {
        return false;
    }
    const PanServo_State_t initial = {
        .pulse_us = PAN_SERVO_CENTER_US,
        .target_us = PAN_SERVO_CENTER_US,
        .mode = PAN_SERVO_MODE_TFMINI,
    };
    return xQueueOverwrite(state_queue, &initial) == pdPASS;
}

bool PanServo_SetTargetUs(uint16_t target_us)
{
    if (target_queue == NULL || target_us < PAN_SERVO_MIN_US ||
        target_us > PAN_SERVO_MAX_US) {
        return false;
    }
    const PanServo_Command_t command = {
        .mode = PAN_SERVO_MODE_MANUAL,
        .target_us = target_us,
    };
    return xQueueOverwrite(target_queue, &command) == pdPASS;
}

bool PanServo_UseTFmini(void)
{
    if (target_queue == NULL) {
        return false;
    }
    const PanServo_Command_t command = {.mode = PAN_SERVO_MODE_TFMINI};
    return xQueueOverwrite(target_queue, &command) == pdPASS;
}

bool PanServo_GetState(PanServo_State_t *state)
{
    if (state == NULL || state_queue == NULL) {
        return false;
    }
    return xQueuePeek(state_queue, state, 0) == pdPASS;
}

static bool PanServo_StartPwm(TIM_HandleTypeDef *timer)
{
    if (timer == NULL || timer->Instance != TIM4) {
        return false;
    }

    /* TIM4 uses APB1. Require 1 timer count = 1 us and period = 20 ms.
     * This detects an incompatible clock/prescaler change in CubeMX.
     */
    RCC_ClkInitTypeDef clocks;
    uint32_t flash_latency;
    HAL_RCC_GetClockConfig(&clocks, &flash_latency);
    uint32_t timer_hz = HAL_RCC_GetPCLK1Freq();
    if (clocks.APB1CLKDivider != RCC_HCLK_DIV1) {
        timer_hz *= 2U;
    }
    if (timer_hz != (timer->Init.Prescaler + 1U) * 1000000U ||
        __HAL_TIM_GET_AUTORELOAD(timer) != 19999U) {
        return false;
    }

    __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_1, PAN_SERVO_CENTER_US);
    /* Load the initial CCR/preload before enabling the very first pulse. */
    if (HAL_TIM_GenerateEvent(timer, TIM_EVENTSOURCE_UPDATE) != HAL_OK) {
        return false;
    }
    __HAL_TIM_CLEAR_FLAG(timer, TIM_FLAG_UPDATE);
    return HAL_TIM_PWM_Start(timer, TIM_CHANNEL_1) == HAL_OK;
}

static uint16_t PanServo_Ramp(uint16_t current_us, uint16_t target_us)
{
    if (current_us < target_us) {
        uint16_t remaining = target_us - current_us;
        return current_us + (remaining < PAN_SERVO_STEP_US ?
                              remaining : PAN_SERVO_STEP_US);
    }
    uint16_t remaining = current_us - target_us;
    return current_us - (remaining < PAN_SERVO_STEP_US ?
                          remaining : PAN_SERVO_STEP_US);
}

static uint16_t PanServo_DistanceToPulse(uint16_t distance_cm)
{
    uint32_t limited_cm = distance_cm;
    if (limited_cm < PAN_SERVO_DISTANCE_NEAR_CM) {
        limited_cm = PAN_SERVO_DISTANCE_NEAR_CM;
    } else if (limited_cm > PAN_SERVO_DISTANCE_FAR_CM) {
        limited_cm = PAN_SERVO_DISTANCE_FAR_CM;
    }
    const uint32_t span_cm = PAN_SERVO_DISTANCE_FAR_CM - PAN_SERVO_DISTANCE_NEAR_CM;
    const uint32_t span_us = PAN_SERVO_MAX_US - PAN_SERVO_MIN_US;
    uint32_t offset_us = ((limited_cm - PAN_SERVO_DISTANCE_NEAR_CM) * span_us +
                          span_cm / 2U) / span_cm;
#if PAN_SERVO_DISTANCE_REVERSED
    return (uint16_t)(PAN_SERVO_MAX_US - offset_us);
#else
    return (uint16_t)(PAN_SERVO_MIN_US + offset_us);
#endif
}

static void PanServo_UpdateFromTFmini(PanServo_State_t *state)
{
    TFMini_Data_t lidar;
    bool available = TFMini_GetData(&lidar);
    uint32_t now_ms = HAL_GetTick();
    bool was_valid = state->input_valid;
    state->distance_cm = lidar.measurement.distance_cm;
    state->input_valid = available && lidar.has_sample && lidar.measurement.valid &&
                         (uint32_t)(now_ms - lidar.received_ms) <= TFMINI_STALE_MS;

    if (!state->input_valid) {
        /* Stop advancing the command: do not finish an old ramp after data loss. */
        state->target_us = state->pulse_us;
        return;
    }

    uint16_t target_us = PanServo_DistanceToPulse(state->distance_cm);
    uint16_t difference = target_us >= state->target_us ?
                          target_us - state->target_us : state->target_us - target_us;
    if (!was_valid || difference >= PAN_SERVO_TARGET_DEADBAND_US ||
        target_us == PAN_SERVO_MIN_US || target_us == PAN_SERVO_MAX_US) {
        state->target_us = target_us;
    }
}

void PanServo_Task(void *argument)
{
    TIM_HandleTypeDef *timer = (TIM_HandleTypeDef *)argument;
    PanServo_State_t state = {
        .pulse_us = PAN_SERVO_CENTER_US,
        .target_us = PAN_SERVO_CENTER_US,
        .mode = PAN_SERVO_MODE_TFMINI,
    };

    if (!PanServo_StartPwm(timer)) {
        Error_Handler();
    }
    state.started = true;
    (void)xQueueOverwrite(state_queue, &state);

    TickType_t next_wake = xTaskGetTickCount();

    for (;;) {
        PanServo_Command_t command;
        if (xQueueReceive(target_queue, &command, 0) == pdPASS) {
            state.mode = command.mode;
            state.input_valid = false;
            if (state.mode == PAN_SERVO_MODE_MANUAL) {
                state.target_us = command.target_us;
            }
        }

        if (state.mode == PAN_SERVO_MODE_TFMINI) {
            PanServo_UpdateFromTFmini(&state);
        }

        state.pulse_us = PanServo_Ramp(state.pulse_us, state.target_us);
        state.moving = state.pulse_us != state.target_us;
        /* HAL PWM configuration enables CCR preload: applied on the next period. */
        __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_1, state.pulse_us);
        (void)xQueueOverwrite(state_queue, &state);
        vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(PAN_SERVO_UPDATE_MS));
    }
}
