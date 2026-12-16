#ifndef SYSTEM_CONFIG_H
#define SYSTEM_CONFIG_H

/* Starting values; servo calibration, delays and all detection gates need
 * experimental tuning. Angles use tenths of a degree to avoid float printf. */
#define PAN_MIN_DEG 0.0f
#define PAN_MAX_DEG 180.0f
#define SCAN_HALF_CYCLE_MS 8000U
#define CONTROL_PERIOD_MS 20U
#define CONTROL_LATE_ALLOWANCE_MS 2U
#define PAN_PWM_MIN_US 500U
#define PAN_PWM_CENTER_US 1500U
#define PAN_PWM_MAX_US 2500U
#ifndef TILT_ENABLE
#define TILT_ENABLE 1
#endif
#define TILT_PWM_MIN_US 1000U
#define TILT_PWM_CENTER_US 1500U
#define TILT_PWM_MAX_US 2000U
/* TILT rows of the background map. The TILT range is 0..45 degrees with
 * 22.5 degrees in the middle. Rows are 2 degrees apart (the LiDAR beam is
 * about 2 degrees wide): 0.5, 2.5, ... 44.5 degrees, so the middle 22.5 is a
 * row of its own. The map is a TILT_ROW_COUNT x BACKGROUND_BINS matrix,
 * stored as 2 bytes per cell. Angles are the servo's nominal TILT angles
 * (TiltServo_AngleTenthsToPulse); move TILT_PWM_MIN_US to shift 0 degrees. */
#if TILT_ENABLE
#define TILT_ROW_COUNT 23U
#define TILT_ROW_FIRST_TENTHS 5U
#define TILT_ROW_STEP_TENTHS 20U
#define TILT_PATROL_ROW 11U /* 22.5 degrees */
#else
#define TILT_ROW_COUNT 1U
#define TILT_ROW_FIRST_TENTHS 800U
#define TILT_ROW_STEP_TENTHS 0U
#define TILT_PATROL_ROW 0U
#endif
#define TILT_START_DEG_TENTHS TILT_ROW_FIRST_TENTHS
#define TILT_MAX_SPEED_TENTHS_S 600U
/* LOCALIZE: rows checked above and below the target's row on its bearing,
 * and the time spent at each of them. */
#define TILT_LOCALIZE_ROWS 3U
#define TILT_PROBE_DWELL_MS 600U
/* Radar search: confirmed radar motion while patrolling the middle row sends
 * the scan through the other rows (nearest first, one PAN leg each). There a
 * LiDAR change counts only within this distance of the radar range. The
 * search ends RADAR_SEARCH_HOLD_MS after the last radar motion. */
#define RADAR_SEARCH_RANGE_CM 100U
#define RADAR_SEARCH_HOLD_MS 5000U
/* Mapping a row is repeated (at most this many times) if the radar saw
 * motion during its leg. */
#define TILT_MAP_MAX_RETRIES 2U
#define SERVO_SETTLE_MS 200U
#define PAN_MAX_SPEED_TENTHS_S 600U
#define SEARCH_SPEED_TENTHS_S 360U /* 36 deg/s */
#define TRACK_FILTER_MIN_OBSERVATIONS 5U
#define LOCALIZE_STEP_TENTHS 40U
#define LOCALIZE_SEARCH_RANGE_TENTHS 300U
#define LOCALIZE_SAMPLE_TIMEOUT_MS 600U
#define LOCALIZE_DIRECTION_MIN_TENTHS_S 5U
#define LIDAR_MAX_AGE_MS 300U
#define RADAR_MAX_AGE_MS 500U
#define LIDAR_TRANSPORT_DELAY_MS 20U
#define RADAR_TRANSPORT_DELAY_MS 40U
#define SERVO_LAG_MS 60U
#define ANGLE_UNCERTAINTY_TENTHS 20U
#define ORIENTATION_HISTORY_SIZE 64U
#define ORIENTATION_MAX_GAP_MS 80U

#define VERIFY_DURATION_MS 500U
#define VERIFY_MIN_LIDAR_SAMPLES 2U
#define VERIFY_MIN_RADAR_SAMPLES 3U
#define LOCALIZE_MIN_LIDAR_SAMPLES 2U
#define VERIFY_LIDAR_COHERENCE_CM 15U
#define RADAR_MOTION_MIN_CMS 80U
#define RADAR_MOTION_MAX_CMS 300U
#define RADAR_MOTION_CONFIRM_SAMPLES 3U
#define RADAR_RANGE_COHERENCE_CM 60U
#define RADAR_LIDAR_ASSOCIATION_CM 50U
#define EVENT_CONFIRM_SAMPLES 3U
#define EVENT_LIDAR_MAX_ANGLE_STEP_TENTHS 30U
#define EVENT_COOLDOWN_MS 2000U
#define LIDAR_REPEAT_SUPPRESSION_MS 32000U
#define BACKGROUND_BINS 181U
#define BACKGROUND_THRESHOLD_CM 30U
#define BACKGROUND_CONFIRM_PASSES 2U
#define BACKGROUND_STABLE_TOLERANCE_CM 15U
#define BACKGROUND_READY_MIN_BINS 145U
/* A return in a direction mapped as empty (no LiDAR return in both mapping
 * legs) is foreground only up to this range; returns near the 12 m limit are
 * too unreliable. Such events need more consecutive, distance-coherent
 * samples than changes against a known wall, to reject single noise returns. */
#define BACKGROUND_OPEN_MAX_CM 1000U
#define EVENT_OPEN_CONFIRM_SAMPLES 5U
#define EVENT_OPEN_COHERENCE_CM 35U

#define ACQUIRE_TIMEOUT_MS 12000U /* Kept for source compatibility with old tests. */
#define ACQUIRE_LOCAL_RANGE_TENTHS 80U /* Legacy setting; active state is LOCALIZE. */
#define RADAR_SECTOR_HALF_TENTHS 500U
#define TRACK_SEARCH_RANGE_TENTHS 80U
#define TRACK_SEARCH_RANGE_DEG (TRACK_SEARCH_RANGE_TENTHS / 10.0f)
#define LOST_SEARCH_RANGE_1_TENTHS 80U
#define LOST_SEARCH_RANGE_2_TENTHS 150U
#define LOST_SEARCH_RANGE_3_TENTHS 300U
#define LOST_SEARCH_RANGE_1_DEG (LOST_SEARCH_RANGE_1_TENTHS / 10.0f)
#define LOST_SEARCH_RANGE_2_DEG (LOST_SEARCH_RANGE_2_TENTHS / 10.0f)
#define LOST_SEARCH_RANGE_3_DEG (LOST_SEARCH_RANGE_3_TENTHS / 10.0f)
#define LOST_STAGE_MS 4000U
#define TRACK_LOST_SAMPLES 3U
#define TRACK_SENSOR_STALE_MS 300U
#define TARGET_TRACK_MAX_CM 1000U
#define TARGET_CONFIRM_PASSES 1U
#define TARGET_HISTORY_MAX_GAP_MS 2500U
#define TARGET_REACQUIRE_MAX_GAP_MS 15000U
#define TARGET_OBSERVATION_MAX_AGE_MS 1000U
#define TARGET_ASSOCIATION_DISTANCE_CM 35U
#define TARGET_MAX_RADIAL_SPEED_CM_S 300U
#define TARGET_ASSOCIATION_ANGLE_TENTHS 40U
#define TARGET_MAX_ANGULAR_SPEED_TENTHS_S 600U
#define TARGET_PREDICTION_HORIZON_MS 500U
#define TARGET_STEERING_LEAD_MS 150U
#define TARGET_VELOCITY_MIN_INTERVAL_MS 200U
#define KALMAN_ACCEL_VARIANCE 25.0f
#define KALMAN_MEASUREMENT_VARIANCE 4.0f
#define KALMAN_INITIAL_ANGLE_VARIANCE 4.0f
#define KALMAN_INITIAL_RATE_VARIANCE 400.0f
#define KALMAN_INNOVATION_GATE_SIGMA 3.0f
#define KALMAN_MAX_COVARIANCE 1000000.0f
#define KALMAN_HOLD_ANGLE_VARIANCE_RATE 25.0f
#define KALMAN_HOLD_RATE_VARIANCE_RATE 100.0f
#define SEARCH_MIN_HITS 3U
#define TELEMETRY_INTERVAL_MS 1000U

#endif
