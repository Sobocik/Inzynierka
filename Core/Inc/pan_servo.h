#ifndef PAN_SERVO_H
#define PAN_SERVO_H

#include <stdbool.h>
#include <stdint.h>

/* Poczatkowy zakres do uruchomienia PAN; jednostka: mikrosekundy.
 * Rzeczywiste katy ustalimy podczas kalibracji mechanizmu.
 */
#define PAN_SERVO_MIN_US           1300U
#define PAN_SERVO_CENTER_US        1500U
#define PAN_SERVO_MAX_US           1700U
#define PAN_SERVO_STEP_US          5U
#define PAN_SERVO_UPDATE_MS        20U

/* Mapowanie odleglosci TFmini na MIN_US..MAX_US. */
#define PAN_SERVO_DISTANCE_NEAR_CM 20U
#define PAN_SERVO_DISTANCE_FAR_CM  100U
#define PAN_SERVO_TARGET_DEADBAND_US 5U

/* 1 odwraca kierunek: blisko -> MAX_US, daleko -> MIN_US. */
#ifndef PAN_SERVO_DISTANCE_REVERSED
#define PAN_SERVO_DISTANCE_REVERSED 0
#endif

typedef enum {
    PAN_SERVO_MODE_TFMINI,
    PAN_SERVO_MODE_MANUAL
} PanServo_Mode_t;

typedef struct {
    uint16_t pulse_us;         /* Impuls zadany na PWM, nie pomiar polozenia. */
    uint16_t target_us;
    uint16_t distance_cm;      /* Ostatnia probka odczytana przez zadanie PAN. */
    PanServo_Mode_t mode;
    bool started;
    bool input_valid;         /* Probka TFmini jest poprawna i swieza. */
    bool moving;              /* Trwa zmiana impulsu zadanego. */
} PanServo_State_t;

/* Wywolac przed uruchomieniem schedulera. */
bool PanServo_Create(void);

/* Argument zadania: &htim4. Wyjscie: TIM4 CH1, PB6. */
void PanServo_Task(void *argument);

/* API dla innych zadan: nowy cel wlacza sterowanie reczne.
 * Zwraca false dla celu poza MIN_US..MAX_US lub przed Create().
 */
bool PanServo_SetTargetUs(uint16_t target_us);
/* Powrot ze sterowania recznego do odleglosci TFmini. */
bool PanServo_UseTFmini(void);
bool PanServo_GetState(PanServo_State_t *state);

#endif
