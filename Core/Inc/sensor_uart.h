#ifndef SENSOR_UART_H
#define SENSOR_UART_H

#include "main.h"
#include "FreeRTOS.h"
#include "queue.h"
#include <stdbool.h>

#define SENSOR_UART_RX_CAPACITY 256U
#define SENSOR_UART_WAIT_MS 100U

typedef struct {
    uint32_t received_ms;
    uint32_t stream_id;  /* Changes after data loss: discard a partial frame. */
    uint8_t value;
} SensorUartByte_t;

typedef struct {
    uint32_t raw_bytes;
    uint32_t dropped_bytes;
    uint32_t uart_errors;
    uint32_t restart_errors;
} SensorUartStats_t;

typedef struct {
    UART_HandleTypeDef *huart;
    QueueHandle_t queue;
    StaticQueue_t queue_control;
    uint8_t queue_storage[SENSOR_UART_RX_CAPACITY * sizeof(SensorUartByte_t)];
    uint8_t rx_byte;
    volatile uint32_t stream_id;
    volatile SensorUartStats_t stats;
} SensorUart_t;

bool SensorUart_Create(SensorUart_t *receiver);
HAL_StatusTypeDef SensorUart_Start(SensorUart_t *receiver, UART_HandleTypeDef *huart);
bool SensorUart_WaitByte(SensorUart_t *receiver, SensorUartByte_t *byte);
void SensorUart_GetStats(const SensorUart_t *receiver, SensorUartStats_t *stats);
void SensorUart_RxCallback(SensorUart_t *receiver, UART_HandleTypeDef *huart);
void SensorUart_ErrorCallback(SensorUart_t *receiver, UART_HandleTypeDef *huart);

#endif
