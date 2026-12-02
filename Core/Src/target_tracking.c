#include "target_tracking.h"
#include "system_config.h"
#include <stddef.h>

_Static_assert(TARGET_CONFIRM_PASSES >= 3U && TARGET_CONFIRM_PASSES <= UINT8_MAX,
               "Target: at least three separate search passes are required");
_Static_assert(TARGET_MAX_ANGULAR_SPEED_TENTHS_S <= INT16_MAX &&
               TARGET_MAX_RADIAL_SPEED_CM_S <= INT16_MAX,
               "Target: velocity representation exceeded");
_Static_assert((uint64_t)TARGET_REACQUIRE_MAX_GAP_MS *
               TARGET_MAX_ANGULAR_SPEED_TENTHS_S < INT32_MAX &&
               (uint64_t)TARGET_REACQUIRE_MAX_GAP_MS *
               TARGET_MAX_RADIAL_SPEED_CM_S < INT32_MAX,
               "Target: association extrapolation would overflow");

static uint32_t TargetTracking_Abs(int32_t value)
{
    return (uint32_t)(value < 0 ? -value : value);
}

static int16_t TargetTracking_LimitVelocity(int32_t value, int32_t maximum)
{
    if (value < -maximum) {
        value = -maximum;
    } else if (value > maximum) {
        value = maximum;
    }
    return (int16_t)value;
}

static uint16_t TargetTracking_LimitAngle(int32_t angle)
{
    if (angle < 0) {
        return 0U;
    }
    return angle > 1800 ? 1800U : (uint16_t)angle;
}

static bool TargetTracking_Associated(const TargetTracker_t *tracker,
                                      const TargetObservation_t *observation,
                                      uint32_t elapsed_ms, KalmanFilter *corrected)
{
    int32_t expected_distance = tracker->distance_cm;
    KalmanPrediction prediction;
    KalmanPredictionMode mode = tracker->reacquiring ?
        KALMAN_PREDICT_COAST : KALMAN_PREDICT_MEASUREMENT;
    if (!KalmanFilter_Predict(&tracker->filter, observation->received_ms, mode, &prediction))
        return false;
    if (tracker->velocity_valid) {
        uint32_t prediction_ms = elapsed_ms;
        if (tracker->reacquiring && prediction_ms > TARGET_PREDICTION_HORIZON_MS) {
            prediction_ms = TARGET_PREDICTION_HORIZON_MS;
        }
        expected_distance += (int32_t)tracker->radial_velocity_cm_s *
                             (int32_t)prediction_ms / 1000;
    }
    uint32_t gate_time = elapsed_ms < TARGET_PREDICTION_HORIZON_MS ?
                         elapsed_ms : TARGET_PREDICTION_HORIZON_MS;
    uint32_t distance_gate = TARGET_ASSOCIATION_DISTANCE_CM +
                            TARGET_MAX_RADIAL_SPEED_CM_S * gate_time / 1000U;
    uint32_t angle_gate = TARGET_ASSOCIATION_ANGLE_TENTHS +
                         TARGET_MAX_ANGULAR_SPEED_TENTHS_S * gate_time / 1000U;

    float measured_deg = (float)observation->angle_tenths / 10.0f;
    float angle_difference = measured_deg - prediction.angle_deg;
    if (angle_difference < 0.0f) angle_difference = -angle_difference;
    /* Absolute bounds supplement the normalized Kalman innovation gate. A
     * large LOST covariance must not permit arbitrary nearby target swapping.
     * They are gates around the SAME Kalman mean, never a second angle model.
     */
    if (TargetTracking_Abs((int32_t)observation->distance_cm - expected_distance) > distance_gate ||
        angle_difference * 10.0f > (float)angle_gate) return false;
    *corrected = tracker->filter;
    return KalmanFilter_Update(corrected, measured_deg, observation->received_ms, mode);
}

void TargetTracking_Reset(TargetTracker_t *tracker)
{
    if (tracker != NULL) {
        *tracker = (TargetTracker_t){0};
    }
}

bool TargetTracking_Observe(TargetTracker_t *tracker,
                            const TargetObservation_t *observation, uint32_t now_ms)
{
    if (tracker == NULL || observation == NULL || !observation->valid ||
        observation->angle_tenths > 1800U || observation->distance_cm == 0U ||
        observation->distance_cm > TARGET_TRACK_MAX_CM ||
        (uint32_t)(now_ms - observation->received_ms) > TARGET_OBSERVATION_MAX_AGE_MS) {
        return false;
    }
    if ((!tracker->confirmed || tracker->reacquiring) && !observation->evidence) {
        return false;
    }

    uint32_t elapsed_ms = 0U;
    KalmanFilter corrected = {0};
    bool filter_updated = false;
    if (tracker->has_sample) {
        elapsed_ms = observation->received_ms - tracker->last_received_ms;
        if (observation->pass_id == tracker->last_pass_id || elapsed_ms == 0U ||
            elapsed_ms > INT32_MAX) {
            return false;
        }
        const uint32_t maximum_gap = tracker->reacquiring ?
            TARGET_REACQUIRE_MAX_GAP_MS : TARGET_HISTORY_MAX_GAP_MS;
        if (elapsed_ms > maximum_gap ||
            !TargetTracking_Associated(tracker, observation, elapsed_ms, &corrected)) {
            if (tracker->confirmed || tracker->reacquiring) {
                /* Never replace a known identity by an unrelated nearby hit. */
                return false;
            }
            /* A pending acquisition may start a different candidate, but it
             * must earn all confirmations again and have independent evidence.
             */
            TargetTracking_Reset(tracker);
            elapsed_ms = 0U;
        } else {
            filter_updated = true;
        }
    }

    if (!filter_updated && !KalmanFilter_Init(&corrected,
        (float)observation->angle_tenths / 10.0f, 0.0f, observation->received_ms)) return false;

    if (tracker->confirmations < TARGET_CONFIRM_PASSES) {
        tracker->confirmations++;
    }
    bool confirmed = tracker->confirmations >= TARGET_CONFIRM_PASSES;
    if (confirmed && tracker->has_sample &&
        elapsed_ms >= TARGET_VELOCITY_MIN_INTERVAL_MS) {
        /* Range is not part of this azimuth filter. Its simple radial gate
         * retains the existing distance-history derivative. */
        tracker->radial_velocity_cm_s = TargetTracking_LimitVelocity(
            ((int32_t)observation->distance_cm - tracker->distance_cm) * 1000 /
                (int32_t)elapsed_ms,
            TARGET_MAX_RADIAL_SPEED_CM_S);
    }
    tracker->filter = corrected;
    float rate_tenths = corrected.rate_dps * 10.0f;
    tracker->angular_velocity_tenths_s = TargetTracking_LimitVelocity(
        (int32_t)(rate_tenths < 0.0f ? rate_tenths - 0.5f : rate_tenths + 0.5f),
        TARGET_MAX_ANGULAR_SPEED_TENTHS_S);
    tracker->velocity_valid = confirmed;
    tracker->angle_tenths = observation->angle_tenths;
    tracker->distance_cm = observation->distance_cm;
    tracker->last_received_ms = observation->received_ms;
    tracker->last_pass_id = observation->pass_id;
    tracker->has_sample = true;
    tracker->confirmed = confirmed;
    if (confirmed) {
        tracker->reacquiring = false;
    }
    return confirmed;
}

void TargetTracking_BeginReacquire(TargetTracker_t *tracker)
{
    if (tracker != NULL && tracker->has_sample) {
        tracker->confirmed = false;
        tracker->reacquiring = true;
        tracker->confirmations = 0U;
    }
}

uint16_t TargetTracking_PredictAngle(const TargetTracker_t *tracker, uint32_t now_ms)
{
    if (tracker == NULL || !tracker->has_sample) {
        return 900U;
    }
    KalmanPrediction prediction;
    if (!KalmanFilter_Predict(&tracker->filter, now_ms, KALMAN_PREDICT_COAST, &prediction))
        return tracker->angle_tenths; /* Hold the last accepted bearing on failure. */
    return TargetTracking_LimitAngle((int32_t)(prediction.angle_deg * 10.0f + 0.5f));
}

bool TargetTracking_GetEstimate(const TargetTracker_t *tracker, uint32_t now_ms,
                                 TargetEstimate_t *estimate)
{
    if (estimate == NULL) return false;
    *estimate = (TargetEstimate_t){0};
    if (tracker == NULL || !tracker->has_sample) return false;
    KalmanPrediction prediction;
    if (!KalmanFilter_Predict(&tracker->filter, now_ms, KALMAN_PREDICT_COAST, &prediction))
        return false;
    *estimate = (TargetEstimate_t){.angle_deg = tracker->filter.angle_deg,
        .rate_dps = tracker->filter.rate_dps, .predicted_deg = prediction.angle_deg,
        .variance_deg2 = tracker->filter.p00, .predicted_variance_deg2 = prediction.p00,
        .valid = true};
    return true;
}

void TargetTracking_SearchSector(uint16_t center_tenths, uint16_t half_range_tenths,
                                 uint16_t *minimum_tenths, uint16_t *maximum_tenths)
{
    int32_t center = TargetTracking_LimitAngle(center_tenths);
    if (minimum_tenths != NULL) {
        *minimum_tenths = TargetTracking_LimitAngle(center - half_range_tenths);
    }
    if (maximum_tenths != NULL) {
        *maximum_tenths = TargetTracking_LimitAngle(center + half_range_tenths);
    }
}
