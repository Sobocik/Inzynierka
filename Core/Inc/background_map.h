#ifndef BACKGROUND_MAP_H
#define BACKGROUND_MAP_H

#include <stdbool.h>
#include <stdint.h>
#include "system_config.h"

/* Evidence belongs to one of the TWO initial, independent scan legs.
 * min/max check consistency within a leg; representative is their midpoint.
 */
typedef struct {
    uint16_t minimum_cm, maximum_cm, representative_cm, samples;
    bool excluded;
} BackgroundPass;

typedef struct {
    uint16_t distance_cm;
    uint8_t confidence;
    bool valid;
    BackgroundPass passes[BACKGROUND_CONFIRM_PASSES];
} BackgroundPoint;

typedef struct {
    BackgroundPoint points[BACKGROUND_BINS];
    uint16_t confirmed_count;
    bool frozen;
} BackgroundMap_t;

/* Init clears all evidence and unfreezes the map for a manual remapping cycle. */
void BackgroundMap_Init(BackgroundMap_t *map);
/* Only initial leg IDs 1 (0->180) and 2 (180->0) are accepted.
 * Caller associates the measurement with its historical angle and leg ID.
 * No point becomes valid until Freeze after the second leg is complete.
 */
void BackgroundMap_Observe(BackgroundMap_t *map, uint16_t angle_tenths,
                           uint16_t distance_cm, uint32_t pass_id,
                           bool allow_learning);
/* Exclude an oriented bin from confirmation when its LiDAR sample is invalid.
 * Unknown orientation must never be converted into an arbitrary bin.
 */
void BackgroundMap_Exclude(BackgroundMap_t *map, uint16_t angle_tenths, uint32_t pass_id);
/* Finalizes once and makes all subsequent Observe/Exclude/Freeze calls inert.
 * Missing, inconsistent or excluded evidence stays unconfirmed.
 */
void BackgroundMap_Freeze(BackgroundMap_t *map);
bool BackgroundMap_Get(const BackgroundMap_t *map, uint16_t angle_tenths,
                        BackgroundPoint *point);
bool BackgroundMap_IsChange(const BackgroundMap_t *map, uint16_t angle_tenths,
                             uint16_t distance_cm);
uint16_t BackgroundMap_ConfirmedCount(const BackgroundMap_t *map);
/* Ready means all 181 angles have direct or safe bilateral background data,
 * with the configured minimum number of directly confirmed bins. */
bool BackgroundMap_IsReady(const BackgroundMap_t *map);

#endif
