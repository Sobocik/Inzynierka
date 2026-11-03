#include "tfmini.h"
#include "c4001.h"

/* One HAL callback per event; each driver accepts only its own UART. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    TFMini_UART_IrqHandler(huart);
    C4001_UART_IrqHandler(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    TFMini_UART_ErrorHandler(huart);
    C4001_UART_ErrorHandler(huart);
}
