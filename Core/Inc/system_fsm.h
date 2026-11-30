#ifndef SYSTEM_FSM_H
#define SYSTEM_FSM_H
#include "scan_motion.h"
#include "background_map.h"
#include "object_detection.h"
#include "target_tracking.h"
#include "system_config.h"

typedef enum { SYSTEM_SCAN, SYSTEM_VERIFY, SYSTEM_ACQUIRE, SYSTEM_TRACK, SYSTEM_LOST } SystemState;
typedef struct {
    uint32_t received_ms, measurement_ms;
    uint16_t distance_cm, angle_tenths;
    bool has_sample, valid, orientation_valid;
} SystemLidar;
typedef struct {
    uint32_t received_ms;
    uint16_t distance_cm;
    int16_t speed_cms;
    bool has_sample, present, distance_valid, speed_valid;
} SystemRadar;
typedef struct { SystemLidar lidar; SystemRadar radar; } SystemInputs;
typedef struct {
    SystemState state;
    ObjectClassification classification;
    TowerControl_ScanPhase_t scan_phase;
    uint16_t pan_tenths, tilt_tenths, target_tenths, target_distance_cm;
    uint16_t background_points, search_range_tenths, lidar_angle_tenths;
    uint32_t transitions, associated_lidar_ms;
    uint8_t sensor_faults;
    uint8_t background_confidence;
    bool background_here_valid;
    bool target_valid, lidar_orientation_valid;
} SystemStatus;
typedef struct {
    uint16_t min_angle, max_angle, candidate_distance;
    uint32_t hits, angle_sum, distance_sum, last_hit_ms, first_hit_ms, time_sum, pass_id;
    bool forward;
} SystemSearch;
typedef struct {
    SystemStatus status;
    ScanMotion scan;
    BackgroundMap_t background;
    ObjectDetection_t verification;
    TargetTracker_t target;
    SystemInputs event; /* Evidence snapshot at SCAN -> VERIFY. */
    SystemSearch search;
    uint32_t last_update_ms, entered_ms, verify_started_ms, cooldown_ms;
    uint32_t last_lidar_ms, last_radar_ms, last_bg_ms, slew_fraction, arrived_ms;
    uint16_t frozen_angle, saved_scan_angle, candidate_origin_angle, candidate_origin_distance;
    uint8_t radar_motion_count, changed_count, retries, lost_stage;
    bool have_lidar, have_radar, cooldown_active, collecting, resume_pending, arrived, candidate_moved;
} SystemFsm;
void SystemFsm_Init(SystemFsm *fsm, uint32_t now_ms);
void SystemFsm_Update(SystemFsm *fsm, const SystemInputs *inputs, uint32_t now_ms);
const char *SystemFsm_StateName(SystemState state);
const char *SystemFsm_ClassificationName(ObjectClassification classification);
#endif
