#include "object_detection.h"
#include <limits.h>
#include <string.h>

_Static_assert(VERIFY_MIN_LIDAR_SAMPLES >= 2U && VERIFY_MIN_RADAR_SAMPLES >= 2U,
               "Verification needs several independent sensor frames");
_Static_assert(VERIFY_TREND_CONSISTENCY_PERCENT > 50U &&
               VERIFY_TREND_CONSISTENCY_PERCENT <= 100U,
               "Verification trend must dominate noisy reversals");

static bool SinceStart(const ObjectDetection_t *detection, uint32_t received_ms)
{
    /* Unsigned subtraction remains valid if HAL milliseconds wrap. */
    return (uint32_t)(received_ms - detection->started_ms) < UINT32_MAX / 2U;
}

void ObjectDetection_Begin(ObjectDetection_t *detection, uint32_t now_ms)
{
    if (detection != NULL) {
        memset(detection, 0, sizeof(*detection));
        detection->started_ms = now_ms;
    }
}

void ObjectDetection_AddLidar(ObjectDetection_t *detection, uint16_t distance_cm,
                               uint32_t received_ms, bool valid)
{
    if (detection == NULL || !SinceStart(detection, received_ms) ||
        (detection->lidar_has_sample && received_ms == detection->lidar_last_ms)) {
        return;
    }
    if (detection->lidar_has_sample &&
        (uint32_t)(received_ms - detection->lidar_last_ms) > VERIFY_MAX_SAMPLE_GAP_MS) {
        detection->lidar_gap = true;
    }
    detection->lidar_last_valid = valid && distance_cm != 0U;
    if (!detection->lidar_last_valid) {
        return;
    }
    if (!detection->lidar_has_sample) {
        detection->lidar_first_ms = received_ms;
        detection->lidar_first_cm = distance_cm;
        detection->lidar_min_cm = distance_cm;
        detection->lidar_max_cm = distance_cm;
    } else {
        if (distance_cm > detection->lidar_last_cm) {
            detection->lidar_positive_delta += distance_cm - detection->lidar_last_cm;
            detection->lidar_motion_steps++;
        } else if (distance_cm < detection->lidar_last_cm) {
            detection->lidar_negative_delta += detection->lidar_last_cm - distance_cm;
            detection->lidar_motion_steps++;
        }
        if (distance_cm < detection->lidar_min_cm) {
            detection->lidar_min_cm = distance_cm;
        }
        if (distance_cm > detection->lidar_max_cm) {
            detection->lidar_max_cm = distance_cm;
        }
    }
    detection->lidar_last_ms = received_ms;
    detection->lidar_last_cm = distance_cm;
    detection->lidar_has_sample = true;
    if (detection->lidar_samples < UINT16_MAX) {
        detection->lidar_samples++;
        detection->lidar_sum += distance_cm;
    }
}

void ObjectDetection_AddRadar(ObjectDetection_t *detection, uint16_t distance_cm,
                               int16_t speed_cms, uint32_t received_ms,
                               bool present, bool distance_valid, bool speed_valid)
{
    if (detection == NULL || !SinceStart(detection, received_ms) ||
        (detection->radar_has_sample && received_ms == detection->radar_last_ms)) {
        return;
    }
    if (detection->radar_has_sample &&
        (uint32_t)(received_ms - detection->radar_last_ms) > VERIFY_MAX_SAMPLE_GAP_MS) {
        detection->radar_gap = true;
    }
    if (!detection->radar_has_sample) {
        detection->radar_first_ms = received_ms;
    }
    detection->radar_last_ms = received_ms;
    detection->radar_has_sample = true;
    detection->radar_last_cm = distance_cm;
    detection->radar_distance_valid = present && distance_valid;
    int32_t speed = speed_cms;
    if (speed < 0) {
        speed = -speed;
    }
    detection->radar_last_motion = present && speed_valid && (uint32_t)speed >= RADAR_MOTION_MIN_CMS;
    detection->radar_last_quiet = !present || (speed_valid && (uint32_t)speed < RADAR_MOTION_MIN_CMS);
    if (detection->radar_samples < UINT16_MAX) {
        detection->radar_samples++;
    }
    if (detection->radar_last_motion) {
        if (detection->radar_motion_samples < UINT16_MAX) {
            detection->radar_motion_samples++;
        }
        if (detection->radar_motion_run < UINT16_MAX) {
            detection->radar_motion_run++;
        }
        if (detection->radar_motion_run > detection->radar_longest_motion_run) {
            detection->radar_longest_motion_run = detection->radar_motion_run;
        }
    } else {
        detection->radar_motion_run = 0U;
        if (detection->radar_last_quiet && detection->radar_quiet_samples < UINT16_MAX) {
            detection->radar_quiet_samples++;
        }
    }
}

ObjectClassification ObjectDetection_Classify(const ObjectDetection_t *detection)
{
    if (detection == NULL) {
        return OBJECT_UNKNOWN;
    }
    bool lidar_enough = detection->lidar_has_sample && detection->lidar_last_valid &&
        !detection->lidar_gap && detection->lidar_samples >= VERIFY_MIN_LIDAR_SAMPLES &&
        (uint32_t)(detection->lidar_last_ms - detection->lidar_first_ms) >= VERIFY_MIN_SPAN_MS;
    bool radar_enough = detection->radar_has_sample && !detection->radar_gap &&
        detection->radar_samples >= VERIFY_MIN_RADAR_SAMPLES &&
        (uint32_t)(detection->radar_last_ms - detection->radar_first_ms) >= VERIFY_MIN_SPAN_MS;
    bool radar_motion = radar_enough && detection->radar_last_motion &&
        detection->radar_motion_run >= RADAR_MOTION_CONFIRM_SAMPLES;
    bool lidar_stable = lidar_enough &&
        (uint32_t)(detection->lidar_max_cm - detection->lidar_min_cm) <= VERIFY_STABLE_TOLERANCE_CM;
    if (lidar_stable && radar_motion) {
        /* A moving person in the radar cone and a static pot in the laser beam
         * are indistinguishable from this evidence. Never assign radar motion
         * to the pot, even if reported distances happen to agree.
         */
        return OBJECT_UNKNOWN;
    }

    uint32_t path = detection->lidar_positive_delta + detection->lidar_negative_delta;
    uint32_t dominant = detection->lidar_positive_delta > detection->lidar_negative_delta ?
                        detection->lidar_positive_delta : detection->lidar_negative_delta;
    uint16_t net_change = detection->lidar_first_cm > detection->lidar_last_cm ?
                         detection->lidar_first_cm - detection->lidar_last_cm :
                         detection->lidar_last_cm - detection->lidar_first_cm;
    bool lidar_motion = lidar_enough && net_change >= VERIFY_MOTION_DELTA_CM &&
        detection->lidar_motion_steps >= VERIFY_MIN_MOTION_STEPS &&
        (uint64_t)dominant * 100U >= (uint64_t)path * VERIFY_TREND_CONSISTENCY_PERCENT;
    if (lidar_motion) {
        return OBJECT_MOVING;
    }
    if (radar_motion && !detection->lidar_has_sample) {
        /* This confirms potential motion in a broad sector, not its bearing.
         * ACQUIRE still has to find and associate a LiDAR candidate.
         */
        return OBJECT_MOVING;
    }
    if (lidar_stable && radar_enough && detection->radar_motion_samples == 0U &&
        detection->radar_last_quiet && detection->radar_quiet_samples >= VERIFY_MIN_RADAR_SAMPLES) {
        return OBJECT_STATIC;
    }
    return OBJECT_UNKNOWN;
}

uint16_t ObjectDetection_MeanDistance(const ObjectDetection_t *detection)
{
    return detection != NULL && detection->lidar_samples != 0U ?
           (uint16_t)(detection->lidar_sum / detection->lidar_samples) : 0U;
}

ObjectClassification ObjectDetection_ClassifyAt(const ObjectDetection_t *detection,
                                                uint32_t now_ms)
{
    if (detection == NULL ||
        (detection->lidar_has_sample &&
         (uint32_t)(now_ms - detection->lidar_last_ms) > LIDAR_MAX_AGE_MS) ||
        (detection->radar_has_sample &&
         (uint32_t)(now_ms - detection->radar_last_ms) > RADAR_MAX_AGE_MS)) {
        return OBJECT_UNKNOWN;
    }
    return ObjectDetection_Classify(detection);
}

const char *ObjectDetection_Name(ObjectClassification classification)
{
    switch (classification) {
    case OBJECT_STATIC: return "STATIC";
    case OBJECT_MOVING: return "MOVING";
    case OBJECT_UNKNOWN: return "UNKNOWN";
    default: return "UNKNOWN";
    }
}
