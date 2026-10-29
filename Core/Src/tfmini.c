#include "tfmini.h"

volatile TFMini_Data_t tfmini = {0, 0, 0};

static UART_HandleTypeDef *tf_huart = NULL;
static uint8_t tf_rx_byte = 0;
static uint8_t tf_frame[9];
static uint8_t tf_index = 0;

void TFMini_Init(UART_HandleTypeDef *huart)
{
    tf_huart = huart;
    tf_index = 0;
    // Rozpocznij nasluchiwanie pierwszego bajtu w przerwaniu
    HAL_UART_Receive_IT(tf_huart, &tf_rx_byte, 1);
}

void TFMini_UART_IrqHandler(UART_HandleTypeDef *huart)
{
    if (tf_huart == NULL || huart->Instance != tf_huart->Instance) {
        return;
    }

    if (tf_index == 0) {
        if (tf_rx_byte == 0x59) { // Pierwszy bajt naglowka
            tf_frame[0] = 0x59;
            tf_index = 1;
        }
    } else if (tf_index == 1) {
        if (tf_rx_byte == 0x59) { // Drugi bajt naglowka
            tf_frame[1] = 0x59;
            tf_index = 2;
        } else {
            tf_index = 0; // Blad synchronizacji - szukaj od nowa
        }
    } else {
        tf_frame[tf_index++] = tf_rx_byte;

        if (tf_index == 9) { // Odebrano kompletna ramke 9 bajtow
            uint8_t checksum = 0;
            for (uint8_t i = 0; i < 8; i++) {
                checksum += tf_frame[i];
            }

            // Weryfikacja sumy kontrolnej
            if (checksum == tf_frame[8]) {
                tfmini.distance_cm = (uint16_t)(tf_frame[2] | (tf_frame[3] << 8));
                tfmini.strength    = (uint16_t)(tf_frame[4] | (tf_frame[5] << 8));
                tfmini.frames_ok++;
            }
            tf_index = 0;
        }
    }

    // Nasluchuj kolejnego bajtu
    HAL_UART_Receive_IT(tf_huart, &tf_rx_byte, 1);
}

// Glowny callback przerwan UART (wspolny dla calego projektu)
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    TFMini_UART_IrqHandler(huart);
    // Tutaj pozniej dopiszemy 1 linijke dla radaru C4001 (UART4)
}