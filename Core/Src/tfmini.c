#include "tfmini.h"

static SensorUart_t receiver;
static QueueHandle_t latest_sample;
static StaticQueue_t latest_control;
static uint8_t latest_storage[sizeof(TFMini_Data_t)];

bool TFMini_Create(void)
{
    latest_sample = xQueueCreateStatic(1, sizeof(TFMini_Data_t), latest_storage,
                                       &latest_control);
    return latest_sample != NULL && SensorUart_Create(&receiver);
}

void TFMini_Task(void *argument)
{
    TFMini_Parser_t parser = {0};
    TFMini_Data_t data = {0};
    uint32_t stream_id = 0;
    uint32_t previous_ms = 0;
    bool have_previous = false;

    if (SensorUart_Start(&receiver, (UART_HandleTypeDef *)argument) != HAL_OK) {
        Error_Handler();
    }

    for (;;) {
        SensorUartByte_t byte;
        if (!SensorUart_WaitByte(&receiver, &byte)) {
            continue;
        }
        if (byte.stream_id != stream_id ||
            (have_previous && (uint32_t)(byte.received_ms - previous_ms) > 20U)) {
            TFMini_ParserReset(&parser);
        }
        stream_id = byte.stream_id;
        previous_ms = byte.received_ms;
        have_previous = true;

        SensorParseResult_t result = TFMini_ParserFeed(&parser, byte.value,
                                                      &data.measurement);
        if (result == SENSOR_PARSE_FRAME) {
            data.frames_ok++;
            data.received_ms = byte.received_ms;
            data.has_sample = true;
        } else if (result == SENSOR_PARSE_ERROR) {
            data.frames_bad++;
        } else {
            continue;
        }
        (void)xQueueOverwrite(latest_sample, &data);
    }
}

bool TFMini_GetData(TFMini_Data_t *data)
{
    *data = (TFMini_Data_t){0};
    bool available = xQueuePeek(latest_sample, data, 0) == pdPASS;
    SensorUart_GetStats(&receiver, &data->rx);
    return available;
}

void TFMini_UART_IrqHandler(UART_HandleTypeDef *huart)
{
    SensorUart_RxCallback(&receiver, huart);
}

void TFMini_UART_ErrorHandler(UART_HandleTypeDef *huart)
{
    SensorUart_ErrorCallback(&receiver, huart);
}
