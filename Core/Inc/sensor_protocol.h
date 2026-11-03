#ifndef SENSOR_PROTOCOL_H
#define SENSOR_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Pure protocol parsers: no HAL or FreeRTOS dependencies. */
#define TFMINI_MIN_DISTANCE_CM 10U
#define TFMINI_MAX_DISTANCE_CM 1200U
#define TFMINI_MIN_STRENGTH 100U
#define C4001_LINE_CAPACITY 128U

typedef enum {
    SENSOR_PARSE_NONE,
    SENSOR_PARSE_FRAME,
    SENSOR_PARSE_ERROR
} SensorParseResult_t;

typedef struct {
    uint16_t distance_cm;
    uint16_t strength;
    bool valid;
} TFMini_Measurement_t;

typedef struct {
    uint8_t frame[9];
    uint8_t index;
} TFMini_Parser_t;

typedef enum {
    C4001_MODE_UNKNOWN,
    C4001_MODE_PRESENCE,
    C4001_MODE_DISTANCE_SPEED
} C4001_Mode_t;

typedef struct {
    C4001_Mode_t mode;
    uint8_t target_detected;
    uint16_t distance_cm;
    int16_t speed_cms;
    uint32_t energy;
    bool distance_valid;
    bool speed_valid;
} C4001_Measurement_t;

typedef struct {
    char line[C4001_LINE_CAPACITY];
    size_t index;
} C4001_Parser_t;

void TFMini_ParserReset(TFMini_Parser_t *parser);
SensorParseResult_t TFMini_ParserFeed(TFMini_Parser_t *parser, uint8_t byte,
                                    TFMini_Measurement_t *measurement);
void C4001_ParserReset(C4001_Parser_t *parser);
SensorParseResult_t C4001_ParserFeed(C4001_Parser_t *parser, uint8_t byte,
                                   C4001_Measurement_t *measurement);

#endif
