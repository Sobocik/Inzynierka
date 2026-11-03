#include "sensor_uart.h"
#include "task.h"

bool SensorUart_Create(SensorUart_t *receiver)
{
    receiver->queue = xQueueCreateStatic(SENSOR_UART_RX_CAPACITY,
                                        sizeof(SensorUartByte_t),
                                        receiver->queue_storage,
                                        &receiver->queue_control);
    return receiver->queue != NULL;
}

static HAL_StatusTypeDef SensorUart_Arm(SensorUart_t *receiver)
{
    HAL_StatusTypeDef status = HAL_UART_Receive_IT(receiver->huart,
                                                  &receiver->rx_byte, 1);
    if (status != HAL_OK) {
        receiver->stats.restart_errors++;
        receiver->stream_id++;
    }
    return status;
}

HAL_StatusTypeDef SensorUart_Start(SensorUart_t *receiver, UART_HandleTypeDef *huart)
{
    receiver->huart = huart;
    __HAL_UART_CLEAR_OREFLAG(huart);
    return SensorUart_Arm(receiver);
}

bool SensorUart_WaitByte(SensorUart_t *receiver, SensorUartByte_t *byte)
{
    /* Retry a failed rearm even when no further RX interrupt can arrive. */
    taskENTER_CRITICAL();
    if (receiver->huart->RxState == HAL_UART_STATE_READY) {
        __HAL_UART_CLEAR_OREFLAG(receiver->huart);
        (void)SensorUart_Arm(receiver);
    }
    taskEXIT_CRITICAL();
    return xQueueReceive(receiver->queue, byte,
                         pdMS_TO_TICKS(SENSOR_UART_WAIT_MS)) == pdPASS;
}

void SensorUart_GetStats(const SensorUart_t *receiver, SensorUartStats_t *stats)
{
    taskENTER_CRITICAL();
    *stats = receiver->stats;
    taskEXIT_CRITICAL();
}

static bool SensorUart_Matches(const SensorUart_t *receiver,
                              const UART_HandleTypeDef *huart)
{
    return receiver->huart != NULL && receiver->huart->Instance == huart->Instance;
}

void SensorUart_RxCallback(SensorUart_t *receiver, UART_HandleTypeDef *huart)
{
    if (!SensorUart_Matches(receiver, huart)) {
        return;
    }

    BaseType_t task_woken = pdFALSE;
    receiver->stats.raw_bytes++;
    if (huart->ErrorCode == HAL_UART_ERROR_NONE) {
        SensorUartByte_t byte = {
            .received_ms = HAL_GetTick(),
            .stream_id = receiver->stream_id,
            .value = receiver->rx_byte,
        };
        if (xQueueSendFromISR(receiver->queue, &byte, &task_woken) != pdPASS) {
            receiver->stats.dropped_bytes++;
            receiver->stream_id++;
        }
    } else {
        receiver->stats.dropped_bytes++;
        receiver->stream_id++;
    }
    (void)SensorUart_Arm(receiver);
    portYIELD_FROM_ISR(task_woken);
}

void SensorUart_ErrorCallback(SensorUart_t *receiver, UART_HandleTypeDef *huart)
{
    if (!SensorUart_Matches(receiver, huart)) {
        return;
    }
    receiver->stats.uart_errors++;
    receiver->stream_id++;
    /* IT reception only, no DMA: abort clears the HAL RX state synchronously. */
    (void)HAL_UART_AbortReceive(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
    (void)SensorUart_Arm(receiver);
}
