#include "c4001.h"
#include "cmsis_os.h"
#include <string.h>

static SensorUart_t receiver;
static QueueHandle_t latest_sample;
static StaticQueue_t latest_control;
static uint8_t latest_storage[sizeof(C4001_Data_t)];

bool C4001_Create(void)
{
    latest_sample = xQueueCreateStatic(1, sizeof(C4001_Data_t), latest_storage,
                                       &latest_control);
    return latest_sample != NULL && SensorUart_Create(&receiver);
}

static bool C4001_SendCmd(UART_HandleTypeDef *huart, const char *command)
{
    bool sent = HAL_UART_Transmit(huart, (const uint8_t *)command,
                          (uint16_t)strlen(command), 100) == HAL_OK;
    osDelay(pdMS_TO_TICKS(50));
    return sent;
}

void C4001_Task(void *argument)
{
    UART_HandleTypeDef *huart = (UART_HandleTypeDef *)argument;
    C4001_Parser_t parser = {0};
    C4001_Data_t data = {0};
    uint32_t stream_id = 0;
    uint32_t previous_ms = 0;
    bool have_previous = false;

    /* Listen before configuration. The queue collects replies and samples
     * while this task waits between commands. Actual mode comes from frames.
     */
    while (SensorUart_Start(&receiver, huart) != HAL_OK) {
        osDelay(pdMS_TO_TICKS(50U));
    }
    if (!C4001_SendCmd(huart, "sensorStop\r\n")) data.config_errors++;
    if (!C4001_SendCmd(huart, "setRunApp 1\r\n")) data.config_errors++;
    if (!C4001_SendCmd(huart, "sensorStart\r\n")) data.config_errors++;
    /* Missing sensors must not stop unrelated tasks. Report failed TX;
     * protocol mode and freshness still come from actual received frames. */
    (void)xQueueOverwrite(latest_sample, &data);

    for (;;) {
        SensorUartByte_t byte;
        if (!SensorUart_WaitByte(&receiver, &byte)) {
            continue;
        }
        if (byte.stream_id != stream_id ||
            (have_previous && (uint32_t)(byte.received_ms - previous_ms) > 100U)) {
            if (parser.index != 0U) {
                data.frames_bad++;
                (void)xQueueOverwrite(latest_sample, &data);
            }
            C4001_ParserReset(&parser);
        }
        stream_id = byte.stream_id;
        previous_ms = byte.received_ms;
        have_previous = true;

        SensorParseResult_t result = C4001_ParserFeed(&parser, byte.value,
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

bool C4001_GetData(C4001_Data_t *data)
{
    *data = (C4001_Data_t){0};
    bool available = xQueuePeek(latest_sample, data, 0) == pdPASS;
    SensorUart_GetStats(&receiver, &data->rx);
    return available;
}

void C4001_UART_IrqHandler(UART_HandleTypeDef *huart)
{
    SensorUart_RxCallback(&receiver, huart);
}

void C4001_UART_ErrorHandler(UART_HandleTypeDef *huart)
{
    SensorUart_ErrorCallback(&receiver, huart);
}
