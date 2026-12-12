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
    /* Oriented LiDAR frames without a usable return (nothing within range,
     * too weak). Kept apart from radar contamination: "nothing was there"
     * is evidence too, not missing evidence. */
    uint16_t empty_samples;
    bool excluded;
} BackgroundPass;

typedef struct {
    uint16_t distance_cm;
    uint8_t confidence;
    bool valid;
    /* Frozen as empty space: both legs saw only "no return" frames and no
     * radar motion. Any later in-range return here is a foreground change. */
    bool open;
    BackgroundPass passes[BACKGROUND_CONFIRM_PASSES];
} BackgroundPoint;

typedef struct {
    BackgroundPoint points[BACKGROUND_BINS];
    uint16_t confirmed_count;
    uint16_t open_count;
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
/* Record an oriented LiDAR frame that returned no usable range (out of
 * range or too weak). Only a bin that saw nothing else in BOTH legs becomes
 * open; a bin mixing returns and dropouts stays unconfirmed.
 */
void BackgroundMap_ObserveEmpty(BackgroundMap_t *map, uint16_t angle_tenths, uint32_t pass_id);
/* Exclude an oriented bin from confirmation if any known-invalid or
 * radar-contaminated evidence occurred there in either initial leg.
 * Unknown orientation must never be converted into an arbitrary bin.
 */
void BackgroundMap_Exclude(BackgroundMap_t *map, uint16_t angle_tenths, uint32_t pass_id);
/* Finalizes once and makes all subsequent Observe/Exclude/Freeze calls inert.
 * Missing, inconsistent or excluded evidence stays unconfirmed.
 */
void BackgroundMap_Freeze(BackgroundMap_t *map);
bool BackgroundMap_Get(const BackgroundMap_t *map, uint16_t angle_tenths,
                        BackgroundPoint *point);
/* True for a frozen bin confirmed as empty space (no return in both legs). */
bool BackgroundMap_IsOpen(const BackgroundMap_t *map, uint16_t angle_tenths);
/* A valid in-range distance is a change when it differs from the confirmed
 * (or bilaterally interpolated) background at that bearing by at least
 * BACKGROUND_THRESHOLD_CM, or when it appears in open space (up to
 * BACKGROUND_OPEN_MAX_CM). Neighbouring bins are not required to agree.
 */
bool BackgroundMap_IsChange(const BackgroundMap_t *map, uint16_t angle_tenths,
                             uint16_t distance_cm);
uint16_t BackgroundMap_ConfirmedCount(const BackgroundMap_t *map);
uint16_t BackgroundMap_OpenCount(const BackgroundMap_t *map);
/* Ready means every angle is known: confirmed, open, or safely interpolated
 * from both sides, with the configured minimum number of known bins. */
bool BackgroundMap_IsReady(const BackgroundMap_t *map);

#endif
