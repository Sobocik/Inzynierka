#ifndef OBJECT_DETECTION_H
#define OBJECT_DETECTION_H

#include <stdbool.h>
#include <stdint.h>
#include "system_config.h"

typedef enum {
    OBJECT_STATIC,
    OBJECT_MOVING,
    OBJECT_UNKNOWN
} ObjectClassification;

typedef struct {
    uint32_t started_ms;
    uint32_t lidar_first_ms;
    uint32_t lidar_last_ms;
    uint32_t radar_first_ms;
    uint32_t radar_last_ms;
    uint32_t lidar_positive_delta;
    uint32_t lidar_negative_delta;
    uint32_t lidar_sum;
    uint16_t lidar_first_cm;
    uint16_t lidar_last_cm;
    uint16_t lidar_min_cm;
    uint16_t lidar_max_cm;
    uint16_t lidar_samples;
    uint16_t lidar_motion_steps;
    uint16_t radar_samples;
    uint16_t radar_motion_samples;
    uint16_t radar_quiet_samples;
    uint16_t radar_motion_run;
    uint16_t radar_longest_motion_run;
    uint16_t radar_last_cm;
    bool lidar_has_sample;
    bool lidar_last_valid;
    bool radar_has_sample;
    bool lidar_gap;
    bool radar_gap;
    bool radar_last_motion;
    bool radar_last_quiet;
    bool radar_distance_valid;
} ObjectDetection_t;

/* Begin after mechanical settling, then feed only fresh sensor snapshots.
 * Timestamp de-duplication prevents polling one frame from creating evidence.
 */
void ObjectDetection_Begin(ObjectDetection_t *detection, uint32_t now_ms);
void ObjectDetection_AddLidar(ObjectDetection_t *detection, uint16_t distance_cm,
                               uint32_t received_ms, bool valid);
void ObjectDetection_AddRadar(ObjectDetection_t *detection, uint16_t distance_cm,
                               int16_t speed_cms, uint32_t received_ms,
                               bool present, bool distance_valid, bool speed_valid);
ObjectClassification ObjectDetection_Classify(const ObjectDetection_t *detection);
/* Live decision additionally checks whether either recorded sensor has gone
 * stale at the END of the window, even when no new frame arrived to feed.
 */
ObjectClassification ObjectDetection_ClassifyAt(const ObjectDetection_t *detection,
                                                uint32_t now_ms);
uint16_t ObjectDetection_MeanDistance(const ObjectDetection_t *detection);
const char *ObjectDetection_Name(ObjectClassification classification);

#endif
