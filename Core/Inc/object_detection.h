#ifndef OBJECT_DETECTION_H
#define OBJECT_DETECTION_H

#include <stdbool.h>
#include <stdint.h>

enum { VERIFY_SOURCE_LIDAR = 1U, VERIFY_SOURCE_RADAR = 2U };

typedef enum {
    OBJECT_UNKNOWN,
    OBJECT_NO_CONFIRM,
    OBJECT_SEARCH_LIDAR,
    OBJECT_SEARCH_RADAR
} ObjectClassification;

typedef struct {
    uint32_t start_ms, lidar_ms, radar_ms;
    uint16_t lidar_distance_cm;
    uint8_t sources, lidar_hits, radar_hits;
    bool lidar_seen, radar_seen, lidar_valid;
} ObjectDetection_t;

void ObjectDetection_Begin(ObjectDetection_t *detection, uint32_t start_ms, uint8_t sources);
void ObjectDetection_AddLidar(ObjectDetection_t *detection, uint32_t measurement_ms,
                              uint16_t distance_cm, bool valid, bool changed);
void ObjectDetection_AddRadar(ObjectDetection_t *detection, uint32_t measurement_ms, bool moving);
ObjectClassification ObjectDetection_ClassifyAt(const ObjectDetection_t *detection, uint32_t now_ms);
const char *ObjectDetection_Name(ObjectClassification classification);
#endif
