#include "object_detection.h"
#include "system_config.h"

_Static_assert(VERIFY_MIN_LIDAR_SAMPLES >= 2U && VERIFY_MIN_LIDAR_SAMPLES <= UINT8_MAX,
               "LiDAR verification needs independent measurements");
_Static_assert(VERIFY_MIN_RADAR_SAMPLES >= 1U && VERIFY_MIN_RADAR_SAMPLES <= UINT8_MAX,
               "Radar verification needs at least one measurement");

static bool NewInWindow(uint32_t time, uint32_t start, uint32_t previous, bool seen)
{
    uint32_t step = time - previous;
    return (uint32_t)(time - start) <= VERIFY_DURATION_MS &&
           (!seen || (step != 0U && step <= VERIFY_DURATION_MS));
}

void ObjectDetection_Begin(ObjectDetection_t *detection, uint32_t start_ms, uint8_t sources)
{
    *detection = (ObjectDetection_t){.start_ms = start_ms, .sources = sources};
}

void ObjectDetection_AddLidar(ObjectDetection_t *detection, uint32_t measurement_ms,
                              uint16_t distance_cm, bool valid, bool changed)
{
    if (!(detection->sources & VERIFY_SOURCE_LIDAR) ||
        !NewInWindow(measurement_ms, detection->start_ms,
                     detection->lidar_ms, detection->lidar_seen)) {
        return;
    }
    uint16_t previous = detection->lidar_distance_cm;
    uint16_t difference = previous > distance_cm ? previous - distance_cm : distance_cm - previous;
    bool expired = detection->lidar_seen &&
        (uint32_t)(measurement_ms - detection->lidar_ms) > LIDAR_MAX_AGE_MS;
    detection->lidar_seen = true;
    detection->lidar_ms = measurement_ms;
    detection->lidar_valid = valid;
    detection->lidar_distance_cm = distance_cm;

    if (!valid || !changed) {
        detection->lidar_hits = 0U;
    } else if (expired || difference > VERIFY_LIDAR_COHERENCE_CM) {
        detection->lidar_hits = 1U;
    } else if (detection->lidar_hits < VERIFY_MIN_LIDAR_SAMPLES) {
        ++detection->lidar_hits;
    }
}

void ObjectDetection_AddRadar(ObjectDetection_t *detection, uint32_t measurement_ms, bool moving)
{
    /* Compatibility helper for tests and callers that only have a movement flag. */
    ObjectDetection_AddRadarSpeed(detection, measurement_ms, 1, moving);
}

static void AddRadarSpeed(ObjectDetection_t *detection, uint32_t measurement_ms,
                          int16_t speed_cms, bool moving, uint16_t distance_cm,
                          bool distance_valid, bool require_distance)
{
    if (!(detection->sources & VERIFY_SOURCE_RADAR) ||
        !NewInWindow(measurement_ms, detection->start_ms,
                     detection->radar_ms, detection->radar_seen)) {
        return;
    }
    detection->radar_seen = true;
    detection->radar_ms = measurement_ms;
    int8_t direction = speed_cms < 0 ? -1 : (speed_cms > 0 ? 1 : 0);
    if (!moving || direction == 0 ||
        (require_distance && (!distance_valid || distance_cm == 0U))) {
        detection->radar_hits = 0U;
        detection->radar_direction = 0;
    } else if (detection->radar_direction != direction ||
               (require_distance && detection->radar_distance_cm > 0U &&
                (detection->radar_distance_cm > distance_cm ?
                    detection->radar_distance_cm - distance_cm :
                    distance_cm - detection->radar_distance_cm) > RADAR_RANGE_COHERENCE_CM)) {
        detection->radar_direction = direction;
        detection->radar_hits = 1U;
    } else if (detection->radar_hits < VERIFY_MIN_RADAR_SAMPLES) {
        ++detection->radar_hits;
    }
    if (distance_valid && distance_cm > 0U) detection->radar_distance_cm = distance_cm;
}

void ObjectDetection_AddRadarSpeed(ObjectDetection_t *detection, uint32_t measurement_ms,
                                   int16_t speed_cms, bool moving)
{
    AddRadarSpeed(detection, measurement_ms, speed_cms, moving, 0U, false, false);
}

void ObjectDetection_AddRadarSample(ObjectDetection_t *detection, uint32_t measurement_ms,
                                    int16_t speed_cms, bool moving,
                                    uint16_t distance_cm, bool distance_valid)
{
    AddRadarSpeed(detection, measurement_ms, speed_cms, moving,
                  distance_cm, distance_valid, true);
}

ObjectClassification ObjectDetection_ClassifyAt(const ObjectDetection_t *detection, uint32_t now_ms)
{
    bool lidar_current = detection->lidar_seen && detection->lidar_valid &&
        (uint32_t)(now_ms - detection->lidar_ms) <= LIDAR_MAX_AGE_MS;
    bool radar_current = detection->radar_seen &&
        (uint32_t)(now_ms - detection->radar_ms) <= RADAR_MAX_AGE_MS;
    /* A settled, mapped foreground reading gives the useful bearing. Radar is
     * only a coarse motion trigger and must not override that LiDAR evidence. */
    if (lidar_current && detection->lidar_hits >= VERIFY_MIN_LIDAR_SAMPLES) {
        return OBJECT_SEARCH_LIDAR;
    }
    if (radar_current && detection->radar_hits >= VERIFY_MIN_RADAR_SAMPLES) {
        return OBJECT_SEARCH_RADAR;
    }
    return lidar_current || radar_current ? OBJECT_NO_CONFIRM : OBJECT_UNKNOWN;
}

const char *ObjectDetection_Name(ObjectClassification classification)
{
    switch (classification) {
    case OBJECT_NO_CONFIRM: return "NO_CONFIRM";
    case OBJECT_SEARCH_LIDAR: return "SEARCH_LIDAR";
    case OBJECT_SEARCH_RADAR: return "SEARCH_RADAR";
    default: return "UNKNOWN";
    }
}
