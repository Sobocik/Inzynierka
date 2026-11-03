#include "sensor_protocol.h"

#include <string.h>

void TFMini_ParserReset(TFMini_Parser_t *parser)
{
    parser->index = 0;
}

SensorParseResult_t TFMini_ParserFeed(TFMini_Parser_t *parser, uint8_t byte,
                                    TFMini_Measurement_t *measurement)
{
    if (parser->index < 2U) {
        if (byte == 0x59U) {
            parser->frame[parser->index++] = byte;
        } else {
            parser->index = 0;
        }
        return SENSOR_PARSE_NONE;
    }

    parser->frame[parser->index++] = byte;
    if (parser->index < sizeof(parser->frame)) {
        return SENSOR_PARSE_NONE;
    }

    uint8_t checksum = 0;
    for (size_t i = 0; i < sizeof(parser->frame) - 1U; ++i) {
        checksum = (uint8_t)(checksum + parser->frame[i]);
    }

    if (checksum != parser->frame[8]) {
        /* Keep a possible next header after a lost/corrupted byte. */
        for (size_t i = 1; i < sizeof(parser->frame) - 1U; ++i) {
            if (parser->frame[i] == 0x59U && parser->frame[i + 1U] == 0x59U) {
                parser->index = (uint8_t)(sizeof(parser->frame) - i);
                memmove(parser->frame, parser->frame + i, parser->index);
                return SENSOR_PARSE_ERROR;
            }
        }
        parser->index = (byte == 0x59U) ? 1U : 0U;
        parser->frame[0] = 0x59U;
        return SENSOR_PARSE_ERROR;
    }

    measurement->distance_cm = (uint16_t)(parser->frame[2] |
                                         ((uint16_t)parser->frame[3] << 8));
    measurement->strength = (uint16_t)(parser->frame[4] |
                                      ((uint16_t)parser->frame[5] << 8));
    measurement->valid = measurement->distance_cm >= TFMINI_MIN_DISTANCE_CM &&
                         measurement->distance_cm <= TFMINI_MAX_DISTANCE_CM &&
                         measurement->strength >= TFMINI_MIN_STRENGTH &&
                         measurement->strength != UINT16_MAX;
    parser->index = 0;
    return SENSOR_PARSE_FRAME;
}

static bool IsSpace(char ch)
{
    return ch == ' ' || ch == '\t' || ch == '\r';
}

static const char *SkipSpace(const char *text)
{
    while (IsSpace(*text)) {
        ++text;
    }
    return text;
}

static bool ParseUnsigned(const char *text, uint32_t maximum, uint32_t *value)
{
    text = SkipSpace(text);
    if (*text < '0' || *text > '9') {
        return false;
    }

    uint32_t result = 0;
    while (*text >= '0' && *text <= '9') {
        uint32_t digit = (uint32_t)(*text++ - '0');
        if (digit > maximum || result > (maximum - digit) / 10U) {
            return false;
        }
        result = result * 10U + digit;
    }
    if (*SkipSpace(text) != '\0') {
        return false;
    }
    *value = result;
    return true;
}

/* Decimal metres (or m/s) -> cm (or cm/s), nearest integer, ties away from 0.
 * Parse the wire format directly: no float rounding surprises, NaN or infinity.
 */
static bool ParseCentiUnits(const char *text, bool allow_negative,
                           uint32_t maximum_units, int32_t *value)
{
    text = SkipSpace(text);
    bool negative = false;
    if (*text == '-' || *text == '+') {
        negative = *text++ == '-';
        if (negative && !allow_negative) {
            return false;
        }
    }

    uint32_t whole = 0;
    unsigned digits = 0;
    while (*text >= '0' && *text <= '9') {
        uint32_t digit = (uint32_t)(*text++ - '0');
        if (whole > maximum_units / 10U ||
            whole * 10U + digit > maximum_units) {
            return false;
        }
        whole = whole * 10U + digit;
        ++digits;
    }

    uint32_t fraction = 0;
    unsigned fraction_digits = 0;
    bool round_up = false;
    bool nonzero_fraction = false;
    if (*text == '.') {
        ++text;
        while (*text >= '0' && *text <= '9') {
            uint32_t digit = (uint32_t)(*text++ - '0');
            nonzero_fraction |= digit != 0U;
            if (fraction_digits < 2U) {
                fraction = fraction * 10U + digit;
            } else if (fraction_digits == 2U) {
                round_up = digit >= 5U;
            }
            ++fraction_digits;
            ++digits;
        }
    }
    if (digits == 0U || *SkipSpace(text) != '\0' ||
        (whole == maximum_units && nonzero_fraction)) {
        return false;
    }
    if (fraction_digits == 1U) {
        fraction *= 10U;
    }

    int32_t result = (int32_t)(whole * 100U + fraction + (round_up ? 1U : 0U));
    *value = negative ? -result : result;
    return true;
}

static SensorParseResult_t C4001_ParseLine(char *line,
                                         C4001_Measurement_t *measurement)
{
    bool distance_mode = strncmp(line, "$DFDMD,", 7) == 0;
    bool presence_mode = strncmp(line, "$DFHPD,", 7) == 0;
    if (!distance_mode && !presence_mode) {
        return SENSOR_PARSE_NONE;  /* Ignore other replies/firmware messages. */
    }

    char *end = strchr(line, '*');
    if (end == NULL || *SkipSpace(end + 1) != '\0') {
        return SENSOR_PARSE_ERROR;
    }
    *end = '\0';

    char *fields[8];
    size_t count = 1;
    fields[0] = line;
    for (char *p = line; *p != '\0'; ++p) {
        if (*p == ',') {
            if (count == sizeof(fields) / sizeof(fields[0])) {
                return SENSOR_PARSE_ERROR;
            }
            *p = '\0';
            fields[count++] = p + 1;
        }
    }

    if (count != (distance_mode ? 8U : 5U)) {
        return SENSOR_PARSE_ERROR;
    }
    uint32_t detected;
    if (!ParseUnsigned(fields[1], 1U, &detected)) {
        return SENSOR_PARSE_ERROR;
    }

    C4001_Measurement_t parsed = {0};
    parsed.mode = distance_mode ? C4001_MODE_DISTANCE_SPEED : C4001_MODE_PRESENCE;
    parsed.target_detected = (uint8_t)detected;
    if (distance_mode && detected != 0U) {
        uint32_t target_number;
        int32_t distance_cm;
        int32_t speed_cms;
        if (!ParseUnsigned(fields[2], 1U, &target_number) || target_number != 1U ||
            !ParseCentiUnits(fields[3], false, 25U, &distance_cm) ||
            !ParseCentiUnits(fields[4], true, 10U, &speed_cms) ||
            !ParseUnsigned(fields[5], UINT32_MAX, &parsed.energy)) {
            return SENSOR_PARSE_ERROR;
        }
        parsed.distance_cm = (uint16_t)distance_cm;
        parsed.speed_cms = (int16_t)speed_cms;
        parsed.distance_valid = true;
        parsed.speed_valid = true;
    }

    /* Presence/no-target messages must not retain a previous range/speed. */
    *measurement = parsed;
    return SENSOR_PARSE_FRAME;
}

void C4001_ParserReset(C4001_Parser_t *parser)
{
    parser->index = 0;
}

SensorParseResult_t C4001_ParserFeed(C4001_Parser_t *parser, uint8_t byte,
                                   C4001_Measurement_t *measurement)
{
    if (byte == '$') {
        bool interrupted = parser->index != 0U;
        parser->line[0] = '$';
        parser->index = 1;
        return interrupted ? SENSOR_PARSE_ERROR : SENSOR_PARSE_NONE;
    }
    if (parser->index == 0U || byte == '\r') {
        return SENSOR_PARSE_NONE;
    }
    if (byte == '\n') {
        parser->line[parser->index] = '\0';
        parser->index = 0;
        return C4001_ParseLine(parser->line, measurement);
    }
    if (byte < 0x20U && byte != '\t') {
        parser->index = 0;
        return SENSOR_PARSE_ERROR;
    }
    if (parser->index == sizeof(parser->line) - 1U) {
        parser->index = 0;
        return SENSOR_PARSE_ERROR;
    }
    parser->line[parser->index++] = (char)byte;
    return SENSOR_PARSE_NONE;
}
