#include "background_map.h"
#include "sensor_protocol.h"
#include <string.h>

_Static_assert(BACKGROUND_BINS == 181U, "Background expects 1-degree PAN bins");
_Static_assert(BACKGROUND_CONFIRM_PASSES == 2U,
               "Background initialization consists of exactly two scan legs");
_Static_assert(BACKGROUND_STABLE_TOLERANCE_CM <= BACKGROUND_THRESHOLD_CM,
               "Background stability tolerance must not exceed change threshold");
_Static_assert(BACKGROUND_READY_MIN_BINS > 0U && BACKGROUND_READY_MIN_BINS <= BACKGROUND_BINS,
               "Background readiness requires a feasible confirmed sector");

static uint16_t Difference(uint16_t a, uint16_t b)
{
    return a > b ? a - b : b - a;
}

static uint16_t Bin(uint16_t angle_tenths)
{
    return (uint16_t)((angle_tenths + 5U) / 10U);
}

static bool BackgroundAtAngle(const BackgroundMap_t *map, uint16_t angle_tenths,
                              BackgroundPoint *point)
{
    uint16_t center = Bin(angle_tenths);
    if (BackgroundMap_Get(map, angle_tenths, point)) return true;

    /* The 1-degree map is sampled by a moving sensor and can contain gaps.
     * Interpolate only when confirmed bins on both sides agree; a lone neighbor
     * can turn an unmapped wall edge into a false foreground target.
     */
    uint16_t radius = (uint16_t)((ANGLE_UNCERTAINTY_TENTHS + 9U) / 10U);
    for (uint16_t offset = 1U; offset <= radius; ++offset) {
        BackgroundPoint left = {0}, right = {0};
        bool have_left = center >= offset &&
            BackgroundMap_Get(map, (uint16_t)((center - offset) * 10U), &left);
        bool have_right = center + offset < BACKGROUND_BINS &&
            BackgroundMap_Get(map, (uint16_t)((center + offset) * 10U), &right);
        if (have_left && have_right) {
            if (Difference(left.distance_cm, right.distance_cm) > BACKGROUND_STABLE_TOLERANCE_CM)
                return false;
            point->distance_cm = (uint16_t)(((uint32_t)left.distance_cm +
                                              right.distance_cm + 1U) / 2U);
            point->valid = true;
            return true;
        }
    }
    return false;
}

static bool Usable(const BackgroundPass *pass)
{
    return pass->samples != 0U && pass->empty_samples == 0U && !pass->excluded &&
        (uint32_t)(pass->maximum_cm - pass->minimum_cm) <= BACKGROUND_STABLE_TOLERANCE_CM;
}

static bool Empty(const BackgroundPass *pass)
{
    return pass->samples == 0U && pass->empty_samples != 0U && !pass->excluded;
}

static uint8_t Confidence(const BackgroundPoint *point)
{
    bool first = Usable(&point->passes[0]);
    bool second = Usable(&point->passes[1]);
    if (first && second) {
        return Difference(point->passes[0].representative_cm,
                          point->passes[1].representative_cm) <=
               BACKGROUND_STABLE_TOLERANCE_CM ? 2U : 0U;
    }
    return first || second ? 1U : 0U;
}

static void PreliminaryProfile(BackgroundPoint *point)
{
    point->confidence = Confidence(point);
    point->distance_cm = 0U;
    for (uint32_t leg = 0U; leg < BACKGROUND_CONFIRM_PASSES; ++leg) {
        if (Usable(&point->passes[leg])) {
            point->distance_cm = point->passes[leg].representative_cm;
            break;
        }
    }
}

void BackgroundMap_Init(BackgroundMap_t *map)
{
    if (map != NULL) memset(map, 0, sizeof(*map));
}

void BackgroundMap_Exclude(BackgroundMap_t *map, uint16_t angle_tenths, uint32_t pass_id)
{
    if (map == NULL || map->frozen || angle_tenths > 1800U ||
        pass_id < 1U || pass_id > BACKGROUND_CONFIRM_PASSES) return;
    BackgroundPoint *point = &map->points[Bin(angle_tenths)];
    point->passes[pass_id - 1U].excluded = true;
    PreliminaryProfile(point);
}

void BackgroundMap_ObserveEmpty(BackgroundMap_t *map, uint16_t angle_tenths, uint32_t pass_id)
{
    if (map == NULL || map->frozen || angle_tenths > 1800U ||
        pass_id < 1U || pass_id > BACKGROUND_CONFIRM_PASSES) return;
    BackgroundPoint *point = &map->points[Bin(angle_tenths)];
    BackgroundPass *pass = &point->passes[pass_id - 1U];
    if (pass->empty_samples < UINT16_MAX) pass->empty_samples++;
    PreliminaryProfile(point);
}

void BackgroundMap_Observe(BackgroundMap_t *map, uint16_t angle_tenths,
                           uint16_t distance_cm, uint32_t pass_id,
                           bool allow_learning)
{
    if (map == NULL || map->frozen || !allow_learning || angle_tenths > 1800U ||
        pass_id < 1U || pass_id > BACKGROUND_CONFIRM_PASSES) return;
    if (distance_cm < TFMINI_MIN_DISTANCE_CM || distance_cm > TFMINI_MAX_DISTANCE_CM) {
        BackgroundMap_ObserveEmpty(map, angle_tenths, pass_id);
        return;
    }
    BackgroundPoint *point = &map->points[Bin(angle_tenths)];
    BackgroundPass *pass = &point->passes[pass_id - 1U];
    if (pass->samples == 0U) {
        pass->minimum_cm = distance_cm;
        pass->maximum_cm = distance_cm;
    } else {
        if (distance_cm < pass->minimum_cm) pass->minimum_cm = distance_cm;
        if (distance_cm > pass->maximum_cm) pass->maximum_cm = distance_cm;
    }
    if (pass->samples < UINT16_MAX) pass->samples++;
    /* Midpoint of bounded min/max is a simple representative of each leg.
     * Every sample contributes to consistency, never to extra confidence.
     */
    pass->representative_cm = (uint16_t)(((uint32_t)pass->minimum_cm +
                                           pass->maximum_cm + 1U) / 2U);
    /* A preliminary profile is available for diagnostics, but valid stays
     * false throughout mapping. Detection must only use Get()==true.
     */
    PreliminaryProfile(point);
}

void BackgroundMap_Freeze(BackgroundMap_t *map)
{
    if (map == NULL || map->frozen) return;
    map->confirmed_count = 0U;
    map->open_count = 0U;
    for (uint32_t bin = 0U; bin < BACKGROUND_BINS; ++bin) {
        BackgroundPoint *point = &map->points[bin];
        point->confidence = Confidence(point);
        point->valid = point->confidence == BACKGROUND_CONFIRM_PASSES;
        if (point->valid) {
            point->distance_cm = (uint16_t)(((uint32_t)point->passes[0].representative_cm +
                point->passes[1].representative_cm + 1U) / 2U);
            map->confirmed_count++;
        } else {
            point->distance_cm = 0U;
        }
        point->open = !point->valid &&
            Empty(&point->passes[0]) && Empty(&point->passes[1]);
        if (point->open) map->open_count++;
    }
    map->frozen = true;
}

void BackgroundMap_FreezeSingle(BackgroundMap_t *map)
{
    if (map == NULL || map->frozen) return;
    map->confirmed_count = 0U;
    map->open_count = 0U;
    for (uint32_t bin = 0U; bin < BACKGROUND_BINS; ++bin) {
        BackgroundPoint *point = &map->points[bin];
        point->valid = Usable(&point->passes[0]);
        point->confidence = point->valid ? 1U : 0U;
        point->distance_cm = point->valid ? point->passes[0].representative_cm : 0U;
        if (point->valid) map->confirmed_count++;
        point->open = !point->valid && Empty(&point->passes[0]);
        if (point->open) map->open_count++;
    }
    map->frozen = true;
}

void BackgroundMap_Pack(const BackgroundMap_t *map, uint16_t cells[BACKGROUND_BINS])
{
    for (uint32_t bin = 0U; bin < BACKGROUND_BINS; ++bin) {
        const BackgroundPoint *point = &map->points[bin];
        cells[bin] = !map->frozen ? 0U :
            point->valid ? point->distance_cm :
            point->open ? BACKGROUND_CELL_OPEN : 0U;
    }
}

void BackgroundMap_Unpack(BackgroundMap_t *map, const uint16_t cells[BACKGROUND_BINS])
{
    BackgroundMap_Init(map);
    for (uint32_t bin = 0U; bin < BACKGROUND_BINS; ++bin) {
        BackgroundPoint *point = &map->points[bin];
        if (cells[bin] == BACKGROUND_CELL_OPEN) {
            point->open = true;
            map->open_count++;
        } else if (cells[bin] != 0U) {
            point->valid = true;
            point->confidence = 1U;
            point->distance_cm = cells[bin];
            map->confirmed_count++;
        }
    }
    map->frozen = true;
}

bool BackgroundMap_Get(const BackgroundMap_t *map, uint16_t angle_tenths,
                        BackgroundPoint *point)
{
    if (map == NULL || angle_tenths > 1800U || point == NULL) return false;
    *point = map->points[Bin(angle_tenths)];
    return map->frozen && point->valid;
}

bool BackgroundMap_IsOpen(const BackgroundMap_t *map, uint16_t angle_tenths)
{
    return map != NULL && map->frozen && angle_tenths <= 1800U &&
        map->points[Bin(angle_tenths)].open;
}

/* A known bin explains the distance if it is a confirmed surface close to it.
 * Open space explains nothing within BACKGROUND_OPEN_MAX_CM. */
static bool Explains(const BackgroundPoint *point, uint16_t distance_cm)
{
    if (point->valid) {
        return Difference(point->distance_cm, distance_cm) < BACKGROUND_THRESHOLD_CM;
    }
    return !point->open || distance_cm > BACKGROUND_OPEN_MAX_CM;
}

bool BackgroundMap_IsChange(const BackgroundMap_t *map, uint16_t angle_tenths,
                             uint16_t distance_cm)
{
    if (map == NULL || !map->frozen || angle_tenths > 1800U ||
        distance_cm < TFMINI_MIN_DISTANCE_CM || distance_cm > TFMINI_MAX_DISTANCE_CM) {
        return false;
    }
    /* A direction mapped as empty space has no surface to compare against:
     * any return there within BACKGROUND_OPEN_MAX_CM is new foreground. */
    const BackgroundPoint *center = &map->points[Bin(angle_tenths)];
    if (center->open) return !Explains(center, distance_cm);
    BackgroundPoint point;
    if (!BackgroundAtAngle(map, angle_tenths, &point) ||
        Difference(point.distance_cm, distance_cm) < BACKGROUND_THRESHOLD_CM) {
        return false;
    }
    /* A narrow foreground object need not cover every adjacent 1-degree bin.
     * The point already maps the measured bearing; requiring a full neighborhood
     * rejects people near coverage gaps and at depth edges.
     */
    return true;
}

uint16_t BackgroundMap_ConfirmedCount(const BackgroundMap_t *map)
{
    return map != NULL ? map->confirmed_count : 0U;
}

uint16_t BackgroundMap_OpenCount(const BackgroundMap_t *map)
{
    return map != NULL ? map->open_count : 0U;
}

bool BackgroundMap_IsReady(const BackgroundMap_t *map)
{
    if (map == NULL || !map->frozen) return false;
    for (uint32_t bin = 0U; bin < BACKGROUND_BINS; ++bin) {
        BackgroundPoint point = {0};
        if (!map->points[bin].open &&
            !BackgroundAtAngle(map, (uint16_t)(bin * 10U), &point)) return false;
    }
    return (uint32_t)map->confirmed_count + map->open_count >= BACKGROUND_READY_MIN_BINS;
}
