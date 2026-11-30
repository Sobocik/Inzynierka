#ifndef BACKGROUND_MAP_H
#define BACKGROUND_MAP_H

#include <stdbool.h>
#include <stdint.h>
#include "system_config.h"

typedef struct {
    uint16_t distance_cm;
    uint8_t confidence;
    bool valid;
    uint32_t last_pass_id;
    uint16_t candidate_cm;
    uint8_t candidate_confidence;
    uint32_t candidate_pass_id;
} BackgroundPoint;

typedef struct {
    BackgroundPoint points[BACKGROUND_BINS];
    uint16_t confirmed_count;
} BackgroundMap_t;

void BackgroundMap_Init(BackgroundMap_t *map);
/* Only valid, angularly associated samples may be supplied. pass_id changes
 * once per independent sweep, never once per frame or servo update.
 * allow_learning=false leaves both confirmed and candidate data unchanged.
 */
void BackgroundMap_Observe(BackgroundMap_t *map, uint16_t angle_tenths,
                           uint16_t distance_cm, uint32_t pass_id,
                           bool allow_learning);
/* Verified STATIC can build a replacement candidate, but still needs separate
 * passes before a changed confirmed background can be replaced.
 */
void BackgroundMap_RecordStatic(BackgroundMap_t *map, uint16_t angle_tenths,
                                uint16_t distance_cm, uint32_t pass_id);
bool BackgroundMap_Get(const BackgroundMap_t *map, uint16_t angle_tenths,
                        BackgroundPoint *point);
bool BackgroundMap_IsChange(const BackgroundMap_t *map, uint16_t angle_tenths,
                             uint16_t distance_cm);
uint16_t BackgroundMap_ConfirmedCount(const BackgroundMap_t *map);

#endif
