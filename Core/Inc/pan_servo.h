#ifndef PAN_SERVO_H
#define PAN_SERVO_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "system_config.h"

/* Wstepne impulsy dla nominalnego zakresu 0..180 stopni MG90S.
 * Jednostka: mikrosekundy. MIN/MAX wymagaja kalibracji konkretnego serwa;
 * zadany impuls nie jest pomiarem kata walu.
 */
#define PAN_SERVO_MIN_US           PAN_PWM_MIN_US
#define PAN_SERVO_CENTER_US        PAN_PWM_CENTER_US
#define PAN_SERVO_MAX_US           PAN_PWM_MAX_US
#define TILT_SERVO_MIN_US          TILT_PWM_MIN_US
#define TILT_SERVO_CENTER_US       TILT_PWM_CENTER_US
#define TILT_SERVO_MAX_US          TILT_PWM_MAX_US

/* Wylacznym wlascicielem PWM jest TowerControl_Task. TIM4 CH1 / PB6.
 * Start sprawdza konfiguracje timera: 1 us na takt i okres 20 ms.
 */
bool PanServo_Start(TIM_HandleTypeDef *timer, uint16_t initial_us);
bool PanServo_WritePulseUs(TIM_HandleTypeDef *timer, uint16_t pulse_us);

/* Starts PAN and, if TILT_ENABLE, TILT (TIM4 CH2 / PB7).
 * Initial pulses are preloaded before either channel is enabled.
 * TILT starts at TILT_START_DEG_TENTHS; only the owner task may change it
 * (TILT rows of the background map, see system_config.h).
 */
bool PanTilt_Start(TIM_HandleTypeDef *timer);
/* Best-effort output shutdown after an actuator fault, owned by TowerTask. */
void PanTilt_Stop(TIM_HandleTypeDef *timer);
/* Returns false when disabled or outside the calibrated pulse limits. */
bool TiltServo_WritePulseUs(TIM_HandleTypeDef *timer, uint16_t pulse_us);

/* Kat nominalny w dziesiatych czesciach stopnia, ograniczony do 0..1800.
 * To przeliczenie polecenia PWM, nie pomiar polozenia serwa.
 */
uint16_t PanServo_PulseToAngleTenths(uint16_t pulse_us);
uint16_t PanServo_AngleTenthsToPulse(uint16_t angle_tenths);
/* Nominal TILT project coordinates: 0..900 (0..90 degrees). */
uint16_t TiltServo_PulseToAngleTenths(uint16_t pulse_us);
uint16_t TiltServo_AngleTenthsToPulse(uint16_t angle_tenths);

#endif
