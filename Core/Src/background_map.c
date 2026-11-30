#include "background_map.h"
#include "sensor_protocol.h"
#include <string.h>

_Static_assert(BACKGROUND_BINS == 181U, "Background expects 1-degree PAN bins");
_Static_assert(BACKGROUND_CONFIRM_PASSES > 1U && BACKGROUND_CONFIRM_PASSES <= UINT8_MAX,
               "Background must require several independent observations");
_Static_assert(BACKGROUND_STABLE_TOLERANCE_CM <= BACKGROUND_THRESHOLD_CM,
               "Background stability tolerance must not exceed change threshold");

static uint16_t Difference(uint16_t a, uint16_t b)
{
    return a > b ? a - b : b - a;
}

static uint16_t Bin(uint16_t angle_tenths)
{
    return (uint16_t)((angle_tenths + 5U) / 10U);
}

void BackgroundMap_Init(BackgroundMap_t *map)
{
    if (map != NULL) {
        memset(map, 0, sizeof(*map));
    }
}

/* Count each pass at most once, including a pass containing contradictory
 * samples. The first sample of a pass is used to avoid promoting a moving
 * foreground by repeatedly revisiting a bin within the same pass.
 */
static bool Candidate(BackgroundPoint *point, uint16_t distance_cm, uint32_t pass_id)
{
    if (point->candidate_confidence != 0U && point->candidate_pass_id == pass_id) {
        return false;
    }
    if (point->candidate_confidence == 0U ||
        Difference(point->candidate_cm, distance_cm) > BACKGROUND_STABLE_TOLERANCE_CM) {
        point->candidate_cm = distance_cm;
        point->candidate_confidence = 1U;
    } else {
        if (point->candidate_confidence < UINT8_MAX) {
            point->candidate_confidence++;
        }
        point->candidate_cm = (uint16_t)(((uint32_t)point->candidate_cm + distance_cm) / 2U);
    }
    point->candidate_pass_id = pass_id;
    return point->candidate_confidence >= BACKGROUND_CONFIRM_PASSES;
}

static void Reinforce(BackgroundPoint *point, uint16_t distance_cm, uint32_t pass_id)
{
    if (point->last_pass_id == pass_id) {
        return;
    }
    point->last_pass_id = pass_id;
    if (point->confidence < UINT8_MAX) {
        point->confidence++;
    }
    /* Never drift the confirmed range toward a foreground or a depth edge. */
    if (Difference(point->distance_cm, distance_cm) <= BACKGROUND_STABLE_TOLERANCE_CM) {
        point->distance_cm = (uint16_t)(((uint32_t)point->distance_cm * 3U + distance_cm) / 4U);
    }
    point->candidate_confidence = 0U;
}

void BackgroundMap_Observe(BackgroundMap_t *map, uint16_t angle_tenths,
                           uint16_t distance_cm, uint32_t pass_id,
                           bool allow_learning)
{
    if (map == NULL || !allow_learning || angle_tenths > 1800U ||
        distance_cm < TFMINI_MIN_DISTANCE_CM || distance_cm > TFMINI_MAX_DISTANCE_CM) {
        return;
    }
    BackgroundPoint *point = &map->points[Bin(angle_tenths)];
    if (point->valid) {
        if (Difference(point->distance_cm, distance_cm) < BACKGROUND_THRESHOLD_CM) {
            Reinforce(point, distance_cm, pass_id);
        }
        return;
    }
    if (Candidate(point, distance_cm, pass_id)) {
        point->distance_cm = point->candidate_cm;
        point->confidence = point->candidate_confidence;
        point->last_pass_id = pass_id;
        point->candidate_confidence = 0U;
        point->valid = true;
        map->confirmed_count++;
    }
}

void BackgroundMap_RecordStatic(BackgroundMap_t *map, uint16_t angle_tenths,
                                uint16_t distance_cm, uint32_t pass_id)
{
    if (map == NULL || angle_tenths > 1800U ||
        distance_cm < TFMINI_MIN_DISTANCE_CM || distance_cm > TFMINI_MAX_DISTANCE_CM) {
        return;
    }
    BackgroundPoint *point = &map->points[Bin(angle_tenths)];
    if (!point->valid || Difference(point->distance_cm, distance_cm) < BACKGROUND_THRESHOLD_CM) {
        BackgroundMap_Observe(map, angle_tenths, distance_cm, pass_id, true);
        return;
    }
    if (Candidate(point, distance_cm, pass_id)) {
        point->distance_cm = point->candidate_cm;
        point->confidence = point->candidate_confidence;
        point->last_pass_id = pass_id;
        point->candidate_confidence = 0U;
    }
}

bool BackgroundMap_Get(const BackgroundMap_t *map, uint16_t angle_tenths,
                        BackgroundPoint *point)
{
    if (map == NULL || angle_tenths > 1800U || point == NULL) {
        return false;
    }
    *point = map->points[Bin(angle_tenths)];
    return point->valid;
}

bool BackgroundMap_IsChange(const BackgroundMap_t *map, uint16_t angle_tenths,
                             uint16_t distance_cm)
{
    BackgroundPoint point;
    if (distance_cm < TFMINI_MIN_DISTANCE_CM || distance_cm > TFMINI_MAX_DISTANCE_CM ||
        !BackgroundMap_Get(map, angle_tenths, &point) ||
        Difference(point.distance_cm, distance_cm) < BACKGROUND_THRESHOLD_CM) {
        return false;
    }
    uint32_t bin = Bin(angle_tenths);
    const uint32_t radius = (ANGLE_UNCERTAINTY_TENTHS + 9U) / 10U;
    uint32_t first = bin > radius ? bin - radius : 0U;
    uint32_t last = bin + radius < BACKGROUND_BINS ? bin + radius : BACKGROUND_BINS - 1U;
    /* Moving servos have command/measurement angular uncertainty. A nearby
     * background depth edge matching the sample explains the difference;
     * missing neighboring bins are insufficient evidence of a new object.
     */
    for (uint32_t i = first; i <= last; ++i) {
        if (!map->points[i].valid ||
            Difference(map->points[i].distance_cm, distance_cm) < BACKGROUND_THRESHOLD_CM) {
            return false;
        }
    }
    return true;
}

uint16_t BackgroundMap_ConfirmedCount(const BackgroundMap_t *map)
{
    return map != NULL ? map->confirmed_count : 0U;
}
