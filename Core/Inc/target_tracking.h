#ifndef TARGET_TRACKING_H
#define TARGET_TRACKING_H

#include <stdbool.h>
#include <stdint.h>
#include "kalman_filter.h"

/* One observation is the centroid of one local search leg, NOT one beam frame.
 * evidence must be LiDAR-supported motion / a confirmed background difference;
 * radar motion alone does not establish an angular target association.
 */
typedef struct {
    uint16_t angle_tenths;
    uint16_t distance_cm;
    uint32_t received_ms;
    uint32_t pass_id;
    bool valid;
    bool evidence;
} TargetObservation_t;

typedef struct {
    uint16_t angle_tenths;
    uint16_t distance_cm;
    uint32_t last_received_ms;
    uint32_t last_pass_id;
    int16_t angular_velocity_tenths_s;
    int16_t radial_velocity_cm_s;
    uint8_t confirmations;
    bool has_sample;
    bool confirmed;
    bool reacquiring;
    bool velocity_valid;
    KalmanFilter filter;
} TargetTracker_t;

typedef struct {
    float angle_deg;
    float rate_dps;
    float predicted_deg;
    float variance_deg2;
    float predicted_variance_deg2;
    bool valid;
} TargetEstimate_t;

void TargetTracking_Reset(TargetTracker_t *tracker);
/* True only when this observation was accepted and the candidate is confirmed.
 * A false result may mean a pending candidate or a rejected observation.
 * last_received_ms changes only when an observation is accepted.
 */
bool TargetTracking_Observe(TargetTracker_t *tracker,
                            const TargetObservation_t *observation, uint32_t now_ms);
/* Retain the previous identity gates; require fresh supporting evidence again. */
void TargetTracking_BeginReacquire(TargetTracker_t *tracker);
uint16_t TargetTracking_PredictAngle(const TargetTracker_t *tracker, uint32_t now_ms);
bool TargetTracking_GetEstimate(const TargetTracker_t *tracker, uint32_t now_ms,
                                 TargetEstimate_t *estimate);
void TargetTracking_SearchSector(uint16_t center_tenths, uint16_t half_range_tenths,
                                 uint16_t *minimum_tenths, uint16_t *maximum_tenths);

#endif
