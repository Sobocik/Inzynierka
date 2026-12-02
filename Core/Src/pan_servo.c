#include "pan_servo.h"

_Static_assert(PAN_SERVO_MIN_US > 0U &&
               PAN_SERVO_MIN_US < PAN_SERVO_CENTER_US &&
               PAN_SERVO_CENTER_US < PAN_SERVO_MAX_US,
               "PAN: 0 < MIN < CENTER < MAX is required");
_Static_assert(PAN_SERVO_MAX_US < 20000U,
               "PAN pulse must be shorter than the PWM period");
_Static_assert(TILT_SERVO_MIN_US > 0U &&
               TILT_SERVO_MIN_US < TILT_SERVO_CENTER_US &&
               TILT_SERVO_CENTER_US < TILT_SERVO_MAX_US &&
               TILT_SERVO_MAX_US < 20000U,
               "TILT: invalid pulse calibration");
_Static_assert(TILT_START_DEG_TENTHS <= 900U,
               "TILT start must be inside the nominal 0..90 degree range");
_Static_assert(TILT_ENABLE == 0 || TILT_ENABLE == 1,
               "TILT_ENABLE must be 0 or 1");

static bool Servo_TimerCompatible(TIM_HandleTypeDef *timer)
{
    if (timer == NULL || timer->Instance != TIM4) {
        return false;
    }

    /* TIM4 uses APB1. Require 1 timer count = 1 us and period = 20 ms. */
    RCC_ClkInitTypeDef clocks;
    uint32_t flash_latency;
    HAL_RCC_GetClockConfig(&clocks, &flash_latency);
    uint32_t timer_hz = HAL_RCC_GetPCLK1Freq();
    if (clocks.APB1CLKDivider != RCC_HCLK_DIV1) {
        timer_hz *= 2U;
    }
    return timer_hz == (timer->Init.Prescaler + 1U) * 1000000U &&
           __HAL_TIM_GET_AUTORELOAD(timer) == 19999U;
}

static bool Servo_LoadPreload(TIM_HandleTypeDef *timer)
{
    /* Load CCR/preload before enabling the very first pulse. */
    if (HAL_TIM_GenerateEvent(timer, TIM_EVENTSOURCE_UPDATE) != HAL_OK) {
        return false;
    }
    __HAL_TIM_CLEAR_FLAG(timer, TIM_FLAG_UPDATE);
    return true;
}

bool PanServo_Start(TIM_HandleTypeDef *timer, uint16_t initial_us)
{
    if (!Servo_TimerCompatible(timer) ||
        !PanServo_WritePulseUs(timer, initial_us) || !Servo_LoadPreload(timer)) {
        return false;
    }
    return HAL_TIM_PWM_Start(timer, TIM_CHANNEL_1) == HAL_OK;
}

bool PanTilt_Start(TIM_HandleTypeDef *timer)
{
    if (!Servo_TimerCompatible(timer) ||
        !PanServo_WritePulseUs(timer, PAN_SERVO_CENTER_US)) {
        return false;
    }
#if TILT_ENABLE
    if (!TiltServo_WritePulseUs(timer, TiltServo_AngleTenthsToPulse(TILT_START_DEG_TENTHS))) {
        return false;
    }
#endif
    if (!Servo_LoadPreload(timer) ||
        HAL_TIM_PWM_Start(timer, TIM_CHANNEL_1) != HAL_OK) {
        return false;
    }
#if TILT_ENABLE
    if (HAL_TIM_PWM_Start(timer, TIM_CHANNEL_2) != HAL_OK) {
        (void)HAL_TIM_PWM_Stop(timer, TIM_CHANNEL_1);
        return false;
    }
#endif
    return true;
}

bool PanServo_WritePulseUs(TIM_HandleTypeDef *timer, uint16_t pulse_us)
{
    if (timer == NULL || timer->Instance != TIM4 ||
        pulse_us < PAN_SERVO_MIN_US || pulse_us > PAN_SERVO_MAX_US) {
        return false;
    }
    /* CCR preload applies the new command at the next PWM period. */
    __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_1, pulse_us);
    return true;
}

void PanTilt_Stop(TIM_HandleTypeDef *timer)
{
    if (timer == NULL || timer->Instance != TIM4) {
        return;
    }
#if TILT_ENABLE
    (void)HAL_TIM_PWM_Stop(timer, TIM_CHANNEL_2);
#endif
    (void)HAL_TIM_PWM_Stop(timer, TIM_CHANNEL_1);
}

bool TiltServo_WritePulseUs(TIM_HandleTypeDef *timer, uint16_t pulse_us)
{
#if TILT_ENABLE
    if (timer == NULL || timer->Instance != TIM4 ||
        pulse_us < TILT_SERVO_MIN_US || pulse_us > TILT_SERVO_MAX_US) {
        return false;
    }
    __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_2, pulse_us);
    return true;
#else
    (void)timer;
    (void)pulse_us;
    return false;
#endif
}

uint16_t PanServo_PulseToAngleTenths(uint16_t pulse_us)
{
    if (pulse_us <= PAN_SERVO_MIN_US) {
        return 0U;
    }
    if (pulse_us >= PAN_SERVO_MAX_US) {
        return 1800U;
    }
    const uint32_t span_us = PAN_SERVO_MAX_US - PAN_SERVO_MIN_US;
    return (uint16_t)(((uint32_t)(pulse_us - PAN_SERVO_MIN_US) * 1800U +
                       span_us / 2U) / span_us);
}

uint16_t PanServo_AngleTenthsToPulse(uint16_t angle_tenths)
{
    if (angle_tenths >= 1800U) {
        return PAN_SERVO_MAX_US;
    }
    return (uint16_t)(PAN_SERVO_MIN_US +
        ((uint32_t)angle_tenths * (PAN_SERVO_MAX_US - PAN_SERVO_MIN_US) + 900U) / 1800U);
}

uint16_t TiltServo_PulseToAngleTenths(uint16_t pulse_us)
{
    if (pulse_us <= TILT_SERVO_MIN_US) {
        return 0U;
    }
    if (pulse_us >= TILT_SERVO_MAX_US) {
        return 900U;
    }
    const uint32_t span_us = TILT_SERVO_MAX_US - TILT_SERVO_MIN_US;
    return (uint16_t)(((uint32_t)(pulse_us - TILT_SERVO_MIN_US) * 900U +
                       span_us / 2U) / span_us);
}

uint16_t TiltServo_AngleTenthsToPulse(uint16_t angle_tenths)
{
    if (angle_tenths >= 900U) {
        return TILT_SERVO_MAX_US;
    }
    return (uint16_t)(TILT_SERVO_MIN_US +
        ((uint32_t)angle_tenths * (TILT_SERVO_MAX_US - TILT_SERVO_MIN_US) + 450U) / 900U);
}
