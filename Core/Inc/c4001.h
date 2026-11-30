#ifndef INC_C4001_H_
#define INC_C4001_H_

#include "sensor_protocol.h"
#include "sensor_uart.h"
#include "system_config.h"

#define C4001_STALE_MS RADAR_MAX_AGE_MS

typedef struct {
    C4001_Measurement_t measurement;
    uint32_t received_ms;
    uint32_t frames_ok;
    uint32_t frames_bad;
    uint32_t config_errors;
    bool has_sample;
    SensorUartStats_t rx;
} C4001_Data_t;

bool C4001_Create(void);
void C4001_Task(void *argument);
bool C4001_GetData(C4001_Data_t *data);
void C4001_UART_IrqHandler(UART_HandleTypeDef *huart);
void C4001_UART_ErrorHandler(UART_HandleTypeDef *huart);

#endif /* INC_C4001_H_ */
