#ifndef SYSTEM_FSM_H
#define SYSTEM_FSM_H
#include "scan_motion.h"
#include "background_map.h"
#include "object_detection.h"
#include "target_tracking.h"
#include "system_config.h"

typedef enum {
    SYSTEM_SCAN,
    SYSTEM_VERIFY,
    SYSTEM_LOCALIZE,
    SYSTEM_ACQUIRE = SYSTEM_LOCALIZE, /* Compatibility alias; telemetry says LOCALIZE. */
    SYSTEM_TRACK,
    SYSTEM_LOST
} SystemState;
typedef enum { MAP_POSITIONING, MAP_FIRST_SWEEP, MAP_SECOND_SWEEP, MAP_FROZEN } MapPhase;
typedef struct {
    uint32_t received_ms, measurement_ms;
    uint16_t distance_cm, angle_tenths, tilt_tenths;
    bool has_sample, valid, orientation_valid;
} SystemLidar;
typedef struct {
    uint32_t received_ms;
    uint16_t distance_cm, angle_tenths;
    int16_t speed_cms;
    bool has_sample, present, distance_valid, speed_valid, orientation_valid;
} SystemRadar;
typedef struct { SystemLidar lidar; SystemRadar radar; } SystemInputs;
typedef struct {
    SystemState state;
    ObjectClassification classification;
    TowerControl_ScanPhase_t scan_phase;
    MapPhase map_phase;
    uint16_t pan_tenths, tilt_tenths, target_tenths, target_distance_cm;
    uint16_t background_points, background_here_distance_cm, search_range_tenths, lidar_angle_tenths;
    uint16_t predicted_angle_tenths, estimate_stddev_tenths, prediction_stddev_tenths;
    int16_t estimated_angle_tenths, estimated_speed_tenths_s;
    uint32_t transitions, associated_lidar_ms, verify_results;
    uint8_t sensor_faults, verify_trigger;
    uint8_t background_confidence;
    uint8_t target_observations;
    bool background_here_valid, background_ready;
    bool target_valid, lidar_orientation_valid, estimate_valid, filter_guidance_active;
} SystemStatus;
typedef struct {
    uint16_t min_angle, max_angle, candidate_distance;
    uint32_t hits, angle_sum, distance_sum, last_hit_ms, first_hit_ms, time_sum, pass_id;
    bool forward;
} SystemSearch;
typedef struct {
    SystemStatus status;
    ScanMotion scan;
    /* Working map of the TILT row in use (full form). */
    BackgroundMap_t background;
    /* Background map matrix: TILT rows x PAN bins, 2 bytes per cell. */
    uint16_t rows[TILT_ROW_COUNT][BACKGROUND_BINS];
    uint32_t rows_mapped; /* bit i: row i is mapped */
    ObjectDetection_t verification;
    TargetTracker_t target;
    SystemSearch search;
    uint32_t last_update_ms, entered_ms, cooldown_ms, map_started_ms, suppression_ms;
    uint32_t track_settle_until_ms;
    uint32_t last_lidar_ms, last_radar_ms, slew_fraction, arrived_ms;
    uint16_t frozen_angle, saved_scan_angle;
    uint16_t localize_origin_tenths, localize_goal_tenths, localize_offset_tenths;
    uint16_t localize_candidate_angle_tenths, localize_candidate_distance_cm;
    uint16_t radar_sector_angle, radar_motion_distance_cm;
    uint16_t last_change_angle, last_change_distance, event_lidar_angle, event_lidar_distance;
    uint16_t suppressed_angle, suppressed_distance;
    uint8_t radar_motion_count, changed_count, lost_stage, localize_hits;
    uint8_t localize_sweeps, track_missing_count;
    int8_t radar_motion_sign;
    int8_t target_search_direction, localize_direction;
    bool have_lidar, have_radar, cooldown_active, resume_pending, arrived;
    bool remap_requested, suppression_active;
    bool localize_symmetric, localize_opposite_phase, localize_had_target;
    bool localize_alternating, localize_alternate_phase;
    /* level: TILT row in use now; scan_level: row being scanned, restored
     * after an event. localize_level: row where LOCALIZE started. */
    uint8_t level, scan_level, localize_level;
    uint8_t tilt_probe_index; /* 0 = PAN search, 1.. = other TILT row */
    uint8_t radar_search_index, map_retries; /* radar_search_index 0 = patrol */
    uint32_t radar_motion_ms;
    uint16_t radar_search_distance_cm;
    bool map_radar_motion;
    uint16_t tilt_goal_tenths;
    uint32_t tilt_slew_fraction, tilt_arrived_ms;
    bool tilt_arrived, level_change_pending;
} SystemFsm;
void SystemFsm_Init(SystemFsm *fsm, uint32_t now_ms);
void SystemFsm_Update(SystemFsm *fsm, const SystemInputs *inputs, uint32_t now_ms);
/* Applied by the owner at the next normal 0-degree scan boundary. */
void SystemFsm_RequestBackgroundRemap(SystemFsm *fsm);
const char *SystemFsm_StateName(SystemState state);
const char *SystemFsm_ClassificationName(ObjectClassification classification);
#endif
