#ifndef INC_TFMINI_H_
#define INC_TFMINI_H_

#include "sensor_protocol.h"
#include "sensor_uart.h"
#include "system_config.h"

#define TFMINI_STALE_MS LIDAR_MAX_AGE_MS

typedef struct {
    TFMini_Measurement_t measurement;
    uint32_t received_ms;  /* UART frame completion time, not exposure time. */
    uint32_t measurement_ms; /* Estimated exposure time: RX minus configured delay. */
    uint16_t pan_angle_tenths, tilt_angle_tenths;
    uint16_t angle_uncertainty_tenths;
    bool orientation_valid;
    uint32_t frames_ok;
    uint32_t frames_bad;
    bool has_sample;
    SensorUartStats_t rx;
} TFMini_Data_t;

/* Create queues before osKernelStart; task owns UART startup and parsing. */
bool TFMini_Create(void);
void TFMini_Task(void *argument);
bool TFMini_GetData(TFMini_Data_t *data);
void TFMini_UART_IrqHandler(UART_HandleTypeDef *huart);
void TFMini_UART_ErrorHandler(UART_HandleTypeDef *huart);

#endif /* INC_TFMINI_H_ */
