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
                                      uint32_t elapsed_ms)
{
    int32_t expected_angle = tracker->angle_tenths;
    int32_t expected_distance = tracker->distance_cm;
    if (tracker->velocity_valid) {
        /* Association predicts to the observation time. The public display /
         * steering prediction below has a shorter, explicitly limited horizon.
         */
        expected_angle += (int32_t)tracker->angular_velocity_tenths_s *
                          (int32_t)elapsed_ms / 1000;
        expected_distance += (int32_t)tracker->radial_velocity_cm_s *
                             (int32_t)elapsed_ms / 1000;
    }
    uint32_t gate_time = elapsed_ms < TARGET_PREDICTION_HORIZON_MS ?
                         elapsed_ms : TARGET_PREDICTION_HORIZON_MS;
    uint32_t distance_gate = TARGET_ASSOCIATION_DISTANCE_CM +
                            TARGET_MAX_RADIAL_SPEED_CM_S * gate_time / 1000U;
    uint32_t angle_gate = TARGET_ASSOCIATION_ANGLE_TENTHS +
                         TARGET_MAX_ANGULAR_SPEED_TENTHS_S * gate_time / 1000U;

    /* Bounds cannot prove physical identity when two targets overlap. They
     * deliberately prevent an unbounded LOST gate from admitting any surface.
     */
    return TargetTracking_Abs((int32_t)observation->distance_cm - expected_distance) <=
               distance_gate &&
           TargetTracking_Abs((int32_t)observation->angle_tenths - expected_angle) <=
               angle_gate;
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
    if (tracker->has_sample) {
        elapsed_ms = observation->received_ms - tracker->last_received_ms;
        if (observation->pass_id == tracker->last_pass_id || elapsed_ms == 0U ||
            elapsed_ms > INT32_MAX) {
            return false;
        }
        const uint32_t maximum_gap = tracker->reacquiring ?
            TARGET_REACQUIRE_MAX_GAP_MS : TARGET_HISTORY_MAX_GAP_MS;
        if (elapsed_ms > maximum_gap ||
            !TargetTracking_Associated(tracker, observation, elapsed_ms)) {
            if (tracker->confirmed || tracker->reacquiring) {
                /* Never replace a known identity by an unrelated nearby hit. */
                return false;
            }
            /* A pending acquisition may start a different candidate, but it
             * must earn all confirmations again and have independent evidence.
             */
            TargetTracking_Reset(tracker);
            elapsed_ms = 0U;
        }
    }

    if (tracker->confirmations < TARGET_CONFIRM_PASSES) {
        tracker->confirmations++;
    }
    bool confirmed = tracker->confirmations >= TARGET_CONFIRM_PASSES;
    if (confirmed && tracker->has_sample &&
        elapsed_ms >= TARGET_VELOCITY_MIN_INTERVAL_MS) {
        tracker->angular_velocity_tenths_s = TargetTracking_LimitVelocity(
            ((int32_t)observation->angle_tenths - tracker->angle_tenths) * 1000 /
                (int32_t)elapsed_ms,
            TARGET_MAX_ANGULAR_SPEED_TENTHS_S);
        tracker->radial_velocity_cm_s = TargetTracking_LimitVelocity(
            ((int32_t)observation->distance_cm - tracker->distance_cm) * 1000 /
                (int32_t)elapsed_ms,
            TARGET_MAX_RADIAL_SPEED_CM_S);
        tracker->velocity_valid = true;
    }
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
    uint32_t elapsed_ms = now_ms - tracker->last_received_ms;
    if (elapsed_ms > TARGET_PREDICTION_HORIZON_MS) {
        elapsed_ms = TARGET_PREDICTION_HORIZON_MS;
    }
    int32_t angle = tracker->angle_tenths;
    if (tracker->velocity_valid) {
        angle += (int32_t)tracker->angular_velocity_tenths_s * (int32_t)elapsed_ms / 1000;
    }
    return TargetTracking_LimitAngle(angle);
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
