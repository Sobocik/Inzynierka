#ifndef INC_TFMINI_H_
#define INC_TFMINI_H_

#include "main.h"

// Struktura przechowujaca aktualne pomiary z czujnika TFmini-S
typedef struct {
    uint16_t distance_cm;   // Odleglosc w cm (0 - 1200 cm)
    uint16_t strength;      // Sila odbitego sygnalu IR
    uint32_t frames_ok;     // Licznik poprawnie odebranych ramek
} TFMini_Data_t;

// Zmienna globalna dostepna w innych plikach (np. w freertos.c)
extern volatile TFMini_Data_t tfmini;

// Funkcje biblioteki
void TFMini_Init(UART_HandleTypeDef *huart);
void TFMini_UART_IrqHandler(UART_HandleTypeDef *huart);

#endif /* INC_TFMINI_H_ */