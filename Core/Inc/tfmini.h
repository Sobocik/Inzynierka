#ifndef INC_TFMINI_H_
#define INC_TFMINI_H_

#include "main.h"

typedef struct {
    uint16_t distance_cm;
    uint16_t strength;
    uint32_t frames_ok;
    uint32_t raw_bytes;     // Licznik wszystkich odebranych bajtow na pinie PA10
} TFMini_Data_t;

extern volatile TFMini_Data_t tfmini;

void TFMini_Init(UART_HandleTypeDef *huart);
void TFMini_UART_IrqHandler(UART_HandleTypeDef *huart);

#endif /* INC_TFMINI_H_ */