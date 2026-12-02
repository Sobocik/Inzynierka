#ifndef KALMAN_CASES_H
#define KALMAN_CASES_H

/* Regression cases call production filter / tracker entry points. Synthetic
 * trajectories are test inputs, not a second implementation of Kalman math.
 */
#include "kalman_filter.h"
#include "target_tracking.h"
#include <math.h>

static float KFTestAbs(float value) { return value < 0.0f ? -value : value; }
static bool KFTestNear(float first, float second, float tolerance)
{
    return KFTestAbs(first - second) <= tolerance;
}
static bool KFTestSame(const KalmanFilter *first, const KalmanFilter *second)
{
    return first->angle_deg == second->angle_deg && first->rate_dps == second->rate_dps &&
        first->p00 == second->p00 && first->p01 == second->p01 && first->p10 == second->p10 &&
        first->p11 == second->p11 && first->observation_ms == second->observation_ms &&
        first->initialized == second->initialized;
}

static bool TestKalmanInitialization(void)
{
    KalmanFilter filter;
    CHECK(KalmanFilter_Init(&filter, 42.0f, 7.0f, 1000U));
    CHECK(filter.initialized && filter.observation_ms == 1000U);
    CHECK(filter.angle_deg == 42.0f && filter.rate_dps == 7.0f);
    CHECK(filter.p00 == KALMAN_INITIAL_ANGLE_VARIANCE);
    CHECK(filter.p11 == KALMAN_INITIAL_RATE_VARIANCE && filter.p01 == 0.0f && filter.p10 == 0.0f);
    KalmanFilter_Reset(&filter);
    CHECK(!filter.initialized);
    CHECK(!KalmanFilter_Init(&filter, NAN, 0.0f, 1000U) && !filter.initialized);
    CHECK(!KalmanFilter_Init(&filter, 90.0f, INFINITY, 1000U));
    CHECK(!KalmanFilter_Init(&filter, 181.0f, 0.0f, 1000U));
    return true;
}

static bool TestKalmanConstantVelocity(void)
{
    KalmanFilter filter;
    KalmanPrediction prediction;
    CHECK(KalmanFilter_Init(&filter, 40.0f, 8.0f, 1000U));
    CHECK(KalmanFilter_Predict(&filter, 1250U, KALMAN_PREDICT_MEASUREMENT, &prediction));
    CHECK(KFTestNear(prediction.angle_deg, 42.0f, 0.0001f) && prediction.rate_dps == 8.0f);
    CHECK(prediction.p00 > filter.p00 && prediction.p01 > 0.0f && prediction.p01 == prediction.p10);
    /* A new observation's correction uses its actual800ms interval, whereas
     * blind steering below is deliberately limited to500ms.
     */
    CHECK(KalmanFilter_Predict(&filter, 1800U, KALMAN_PREDICT_MEASUREMENT, &prediction));
    CHECK(KFTestNear(prediction.angle_deg, 46.4f, 0.0001f));
    CHECK(KalmanFilter_Update(&filter, 46.4f, 1800U, KALMAN_PREDICT_MEASUREMENT));
    CHECK(KFTestNear(filter.angle_deg, 46.4f, 0.0001f));
    CHECK(KFTestNear(filter.rate_dps, 8.0f, 0.0001f));
    CHECK(filter.observation_ms == 1800U);
    return true;
}

static bool TestKalmanCorrection(void)
{
    KalmanFilter filter;
    KalmanPrediction prior;
    CHECK(KalmanFilter_Init(&filter, 40.0f, 0.0f, 1000U));
    CHECK(KalmanFilter_Predict(&filter, 1200U, KALMAN_PREDICT_MEASUREMENT, &prior));
    CHECK(KalmanFilter_Update(&filter, 43.0f, 1200U, KALMAN_PREDICT_MEASUREMENT));
    CHECK(filter.angle_deg > prior.angle_deg && filter.angle_deg < 43.0f);
    CHECK(filter.rate_dps > 0.0f && filter.p00 < prior.p00);
    CHECK(filter.p01 == filter.p10 && filter.p01 != 0.0f);
    return true;
}

static bool TestKalmanNoiseReduction(void)
{
    static const float noise[] = {1.5f, -1.5f, 1.0f, -1.0f, 0.5f, -0.5f, 0.0f};
    KalmanFilter filter;
    CHECK(KalmanFilter_Init(&filter, 40.0f + noise[0], 0.0f, 1000U));
    float raw_squared_error = 0.0f, filtered_squared_error = 0.0f;
    for (uint32_t sample = 1U; sample <= 120U; ++sample) {
        float truth = 40.0f + 0.4f * (float)sample;
        float measurement = truth + noise[sample % (sizeof(noise) / sizeof(noise[0]))];
        CHECK(KalmanFilter_Update(&filter, measurement, 1000U + sample * 100U,
                                   KALMAN_PREDICT_MEASUREMENT));
        if (sample >= 20U) {
            float raw_error = measurement - truth;
            float filtered_error = filter.angle_deg - truth;
            raw_squared_error += raw_error * raw_error;
            filtered_squared_error += filtered_error * filtered_error;
        }
    }
    /* Same sample count: comparing sums of squared errors is equivalent to
     * comparing RMSE, without taking an unnecessary square root.
     */
    CHECK(filtered_squared_error < raw_squared_error * 0.8f);
    CHECK(KFTestNear(filter.rate_dps, 4.0f, 1.0f));
    return true;
}

static bool TestKalmanOutlierTransaction(void)
{
    KalmanFilter filter;
    CHECK(KalmanFilter_Init(&filter, 30.0f, 2.0f, 1000U));
    for (uint32_t sample = 1U; sample <= 10U; ++sample)
        CHECK(KalmanFilter_Update(&filter, 30.0f + 0.2f * (float)sample,
                                   1000U + sample * 100U, KALMAN_PREDICT_MEASUREMENT));
    KalmanFilter before = filter;
    CHECK(!KalmanFilter_Update(&filter, 140.0f, 2100U, KALMAN_PREDICT_MEASUREMENT));
    CHECK(KFTestSame(&filter, &before));
    CHECK(!KalmanFilter_Update(&filter, NAN, 2100U, KALMAN_PREDICT_MEASUREMENT));
    CHECK(!KalmanFilter_Update(&filter, INFINITY, 2100U, KALMAN_PREDICT_MEASUREMENT));
    CHECK(KFTestSame(&filter, &before));
    CHECK(KalmanFilter_Update(&filter, 32.2f, 2100U, KALMAN_PREDICT_MEASUREMENT));
    return true;
}

static bool TestKalmanDuplicateObservations(void)
{
    KalmanFilter filter;
    CHECK(KalmanFilter_Init(&filter, 50.0f, 0.0f, 1000U));
    KalmanFilter before = filter;
    CHECK(!KalmanFilter_Update(&filter, 51.0f, 1000U, KALMAN_PREDICT_MEASUREMENT));
    CHECK(!KalmanFilter_Update(&filter, 51.0f, 999U, KALMAN_PREDICT_MEASUREMENT));
    CHECK(KFTestSame(&filter, &before));

    TargetTracker_t target;
    TargetTracking_Reset(&target);
    TargetObservation_t observation = {.angle_tenths = 500U, .distance_cm = 300U,
        .received_ms = 1000U, .pass_id = 1U, .valid = true, .evidence = true};
    CHECK(!TargetTracking_Observe(&target, &observation, 1000U));
    CHECK(target.filter.initialized && target.confirmations == 1U);
    before = target.filter;
    observation.received_ms = 1100U;
    observation.angle_tenths = 510U;
    CHECK(!TargetTracking_Observe(&target, &observation, 1100U)); /* Repeatedpass. */
    CHECK(KFTestSame(&target.filter, &before) && target.confirmations == 1U);
    observation.pass_id = 2U;
    observation.received_ms = 1000U;
    CHECK(!TargetTracking_Observe(&target, &observation, 1000U)); /* Repeatedtime. */
    CHECK(KFTestSame(&target.filter, &before));
    observation.received_ms = 1800U;
    CHECK(!TargetTracking_Observe(&target, &observation, 1800U));
    CHECK(target.filter.observation_ms == 1800U && target.confirmations == 2U);
    return true;
}

static bool TestKalmanMissingObservation(void)
{
    KalmanFilter filter;
    KalmanPrediction first, second;
    CHECK(KalmanFilter_Init(&filter, 40.0f, 8.0f, 1000U));
    KalmanFilter before = filter;
    CHECK(KalmanFilter_Predict(&filter, 1100U, KALMAN_PREDICT_COAST, &first));
    CHECK(KalmanFilter_Predict(&filter, 1300U, KALMAN_PREDICT_COAST, &second));
    CHECK(KFTestNear(first.angle_deg, 40.8f, 0.0001f));
    CHECK(KFTestNear(second.angle_deg, 42.4f, 0.0001f));
    CHECK(second.p00 > first.p00 && KFTestSame(&filter, &before));
    CHECK(filter.observation_ms == 1000U);
    return true;
}

static bool TestKalmanBoundedHorizon(void)
{
    KalmanFilter filter;
    KalmanPrediction at_horizon, after_gap;
    CHECK(KalmanFilter_Init(&filter, 40.0f, 8.0f, 1000U));
    CHECK(KalmanFilter_Predict(&filter, 1500U, KALMAN_PREDICT_COAST, &at_horizon));
    CHECK(KalmanFilter_Predict(&filter, 6000U, KALMAN_PREDICT_COAST, &after_gap));
    CHECK(!at_horizon.horizon_limited && after_gap.horizon_limited);
    CHECK(KFTestNear(at_horizon.angle_deg, 44.0f, 0.0001f));
    CHECK(after_gap.angle_deg == at_horizon.angle_deg);
    CHECK(after_gap.p00 > at_horizon.p00 && after_gap.p11 > at_horizon.p11);

    TargetTracker_t target;
    TargetTracking_Reset(&target);
    for (uint32_t pass = 1U; pass <= TARGET_CONFIRM_PASSES; ++pass) {
        TargetObservation_t observation = {.angle_tenths = (uint16_t)(390U + 10U * pass),
            .distance_cm = 300U, .received_ms = 200U + pass * 800U,
            .pass_id = pass, .valid = true, .evidence = true};
        (void)TargetTracking_Observe(&target, &observation, observation.received_ms);
    }
    CHECK(target.confirmed);
    TargetEstimate_t early, late;
    CHECK(TargetTracking_GetEstimate(&target, 3100U, &early));
    CHECK(TargetTracking_GetEstimate(&target, 6000U, &late));
    CHECK(early.valid && late.valid && early.predicted_deg == late.predicted_deg);
    CHECK(late.predicted_variance_deg2 > early.predicted_variance_deg2);
    CHECK(target.filter.observation_ms == 2600U);
    return true;
}

static bool TestKalmanReacquisition(void)
{
    TargetTracker_t target;
    TargetTracking_Reset(&target);
    for (uint32_t pass = 1U; pass <= TARGET_CONFIRM_PASSES; ++pass) {
        TargetObservation_t observation = {.angle_tenths = (uint16_t)(592U + 8U * pass),
            .distance_cm = 300U, .received_ms = 200U + pass * 800U,
            .pass_id = pass, .valid = true, .evidence = true};
        (void)TargetTracking_Observe(&target, &observation, observation.received_ms);
    }
    CHECK(target.confirmed);
    TargetTracking_BeginReacquire(&target);
    KalmanFilter before = target.filter;
    TargetObservation_t unrelated = {.angle_tenths = 1700U, .distance_cm = 900U,
        .received_ms = 6000U, .pass_id = 4U, .valid = true, .evidence = true};
    CHECK(!TargetTracking_Observe(&target, &unrelated, 6000U));
    CHECK(KFTestSame(&target.filter, &before) && target.confirmations == 0U);
    uint16_t compatible_angle = TargetTracking_PredictAngle(&target, 6000U);
    for (uint32_t pass = 4U; pass <= 6U; ++pass) {
        TargetObservation_t observation = {.angle_tenths = compatible_angle, .distance_cm = 300U,
            .received_ms = 6000U + (pass - 4U) * 800U,
            .pass_id = pass, .valid = true, .evidence = true};
        CHECK(TargetTracking_Observe(&target, &observation, observation.received_ms) == (pass == 6U));
        CHECK(target.filter.observation_ms == observation.received_ms);
    }
    CHECK(target.confirmed && !target.reacquiring);
    TargetEstimate_t estimate;
    CHECK(TargetTracking_GetEstimate(&target, 7800U, &estimate));
    CHECK(estimate.valid && isfinite(estimate.predicted_deg) && isfinite(estimate.predicted_variance_deg2));
    return true;
}

static bool TestKalmanEndpoints(void)
{
    KalmanFilter filter;
    KalmanPrediction prediction;
    CHECK(KalmanFilter_Init(&filter, 179.0f, 20.0f, 1000U));
    CHECK(KalmanFilter_Predict(&filter, 1500U, KALMAN_PREDICT_COAST, &prediction));
    CHECK(prediction.angle_deg == 180.0f);
    CHECK(KalmanFilter_Update(&filter, 180.0f, 1800U, KALMAN_PREDICT_MEASUREMENT));
    CHECK(filter.angle_deg <= 180.0f && filter.angle_deg >= 0.0f);
    CHECK(KalmanFilter_Init(&filter, 1.0f, -20.0f, 1000U));
    CHECK(KalmanFilter_Predict(&filter, 1500U, KALMAN_PREDICT_COAST, &prediction));
    CHECK(prediction.angle_deg == 0.0f);
    CHECK(KalmanFilter_Update(&filter, 0.0f, 1800U, KALMAN_PREDICT_MEASUREMENT));
    CHECK(filter.angle_deg <= 180.0f && filter.angle_deg >= 0.0f);
    return true;
}

static bool TestKalmanLongRunCovariance(void)
{
    static const uint32_t intervals[] = {40U, 90U, 120U, 200U, 300U};
    KalmanFilter filter;
    CHECK(KalmanFilter_Init(&filter, 60.0f, 3.0f, 1000U));
    uint32_t now = 1000U;
    float truth = 60.0f, direction = 1.0f;
    for (uint32_t sample = 0U; sample < 1000U; ++sample) {
        uint32_t dt = intervals[sample % (sizeof(intervals) / sizeof(intervals[0]))];
        now += dt;
        truth += direction * 3.0f * (float)dt / 1000.0f;
        if (truth > 120.0f) { truth = 240.0f - truth; direction = -1.0f; }
        if (truth < 60.0f) { truth = 120.0f - truth; direction = 1.0f; }
        float measurement = truth + (sample % 2U == 0U ? 0.6f : -0.6f);
        CHECK(KalmanFilter_Update(&filter, measurement, now, KALMAN_PREDICT_MEASUREMENT));
        CHECK(isfinite(filter.angle_deg) && isfinite(filter.rate_dps));
        CHECK(isfinite(filter.p00) && isfinite(filter.p01) && isfinite(filter.p10) && isfinite(filter.p11));
        CHECK(filter.p00 > 0.0f && filter.p11 > 0.0f && filter.p01 == filter.p10);
        CHECK(filter.p00 <= KALMAN_MAX_COVARIANCE && filter.p11 <= KALMAN_MAX_COVARIANCE);
        CHECK(filter.p00 * filter.p11 - filter.p01 * filter.p10 >= -0.001f);
    }
    KalmanPrediction prediction;
    filter.p00 = NAN;
    CHECK(!KalmanFilter_Predict(&filter, now + 20U, KALMAN_PREDICT_COAST, &prediction));
    return true;
}

#endif
