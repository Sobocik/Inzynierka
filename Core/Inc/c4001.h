#ifndef INC_C4001_H_
#define INC_C4001_H_

#include "main.h"

typedef struct {
    uint8_t  target_detected; // 1 = wykryto obiekt, 0 = brak obiektu
    uint16_t distance_cm;     // Odleglosc od obiektu w cm (np. 245 cm)
    int16_t  speed_cms;       // Predkosc obiektu w cm/s (ujemna = zbliza sie, dodatnia = oddala)
    uint32_t energy;          // Energia odbicia fali radarowej
    uint32_t frames_ok;       // Licznik odebranych ramek tekstowych z radaru
    uint32_t raw_bytes;       // Licznik wszystkich odebranych bajtow na PC11 (diagnostyka kabli)
} C4001_Data_t;

extern volatile C4001_Data_t c4001;

void C4001_Init(UART_HandleTypeDef *huart);
void C4001_UART_IrqHandler(UART_HandleTypeDef *huart);
void C4001_UART_ErrorHandler(UART_HandleTypeDef *huart);

#endif /* INC_C4001_H_ */