#include "c4001.h"
#include <string.h>
#include <stdlib.h>
#include "cmsis_os.h"

volatile C4001_Data_t c4001 = {0, 0, 0, 0, 0, 0};

static UART_HandleTypeDef *c4001_huart = NULL;
static uint8_t c4001_rx_byte = 0;
static char c4001_line[96];
static uint8_t c4001_index = 0;

// Pomocnicza funkcja wysylajaca komende tekstowa do radaru
static void C4001_SendCmd(const char *cmd)
{
    if (c4001_huart != NULL) {
        HAL_UART_Transmit(c4001_huart, (uint8_t*)cmd, strlen(cmd), 100);
    }
}

// Parsowanie ramki tekstowej z radaru C4001 ($DFDMD lub $DFHPD)
static void C4001_ParseLine(char *line)
{
    // 1. Tryb Speed & Distance: $DFDMD,targets,state,range_m,speed_ms,energy,...*
    if (strncmp(line, "$DFDMD", 6) == 0) {
        char *p = line;
        int field = 0;

        while (*p != '\0') {
            if (*p == ',') {
                field++;
                p++;
                if (field == 1) {
                    c4001.target_detected = (uint8_t)atoi(p);
                } else if (field == 3) {
                    float dist_m = strtof(p, NULL);
                    c4001.distance_cm = (uint16_t)(dist_m * 100.0f);
                } else if (field == 4) {
                    float spd_ms = strtof(p, NULL);
                    c4001.speed_cms = (int16_t)(spd_ms * 100.0f);
                } else if (field == 5) {
                    c4001.energy = (uint32_t)atol(p);
                    break;
                }
            } else {
                p++;
            }
        }
        c4001.frames_ok++;
    }
    // 2. Tryb Presence (domyslny): $DFHPD,presence,...*
    else if (strncmp(line, "$DFHPD", 6) == 0) {
        char *comma = strchr(line, ',');
        if (comma != NULL) {
            c4001.target_detected = (uint8_t)atoi(comma + 1);
        }
        c4001.frames_ok++;
    }
}

void C4001_Init(UART_HandleTypeDef *huart)
{
    c4001_huart = huart;
    c4001_index = 0;

    // Wymuszenie predkosci 9600 bps (fabryczna predkosc radaru DFRobot C4001)
    c4001_huart->Init.BaudRate = 9600;
    HAL_UART_Init(c4001_huart);

    // Przelaczenie radaru w tryb pomiaru dystansu i predkosci (Speed/Distance mode = 1)
    C4001_SendCmd("sensorStop\r\n");
    osDelay(50);
    C4001_SendCmd("setRunApp 1\r\n");
    osDelay(50);
    C4001_SendCmd("sensorStart\r\n");
    osDelay(50);

    // Wyczysc ewentualna flage bledu Overrun (ORE) i rozpocznij nasluchiwanie w przerwaniach
    __HAL_UART_CLEAR_OREFLAG(c4001_huart);
    HAL_UART_Receive_IT(c4001_huart, &c4001_rx_byte, 1);
}

void C4001_UART_IrqHandler(UART_HandleTypeDef *huart)
{
    if (c4001_huart == NULL || huart->Instance != c4001_huart->Instance) {
        return;
    }

    c4001.raw_bytes++;

    if (c4001_rx_byte == '\n') {
        c4001_line[c4001_index] = '\0';
        if (c4001_index > 5) {
            C4001_ParseLine(c4001_line);
        }
        c4001_index = 0;
    } else if (c4001_rx_byte != '\r') {
        if (c4001_index < sizeof(c4001_line) - 1) {
            c4001_line[c4001_index++] = (char)c4001_rx_byte;
        } else {
            c4001_index = 0; // Zabezpieczenie przed przepelnieniem bufora
        }
    }

    HAL_UART_Receive_IT(c4001_huart, &c4001_rx_byte, 1);
}

void C4001_UART_ErrorHandler(UART_HandleTypeDef *huart)
{
    if (c4001_huart != NULL && huart->Instance == c4001_huart->Instance) {
        __HAL_UART_CLEAR_OREFLAG(c4001_huart);
        c4001_index = 0;
        HAL_UART_Receive_IT(c4001_huart, &c4001_rx_byte, 1);
    }
}