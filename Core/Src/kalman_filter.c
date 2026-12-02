#include "kalman_filter.h"
#include "system_config.h"
#include <math.h>
#include <stddef.h>

#define KALMAN_MIN_VARIANCE 0.000001f

static float AbsFloat(float value) { return value < 0.0f ? -value : value; }
static float BoundAngle(float value)
{
    return value < PAN_MIN_DEG ? PAN_MIN_DEG : value > PAN_MAX_DEG ? PAN_MAX_DEG : value;
}
static float BoundRate(float value)
{
    const float limit = (float)TARGET_MAX_ANGULAR_SPEED_TENTHS_S / 10.0f;
    return value < -limit ? -limit : value > limit ? limit : value;
}

/* Symmetrize roundoff and retain a positive semidefinite 2x2 covariance.
 * Scaling all entries together preserves its shape if the safety cap is hit.
 * A materially invalid covariance is rejected, never hidden by a reset.
 */
static bool Covariance(float *p00, float *p01, float *p10, float *p11)
{
    if (!isfinite(*p00) || !isfinite(*p01) || !isfinite(*p10) || !isfinite(*p11) ||
        *p00 < 0.0f || *p11 < 0.0f) return false;
    float cross = 0.5f * *p01 + 0.5f * *p10;
    float largest = *p00 > *p11 ? *p00 : *p11;
    if (AbsFloat(cross) > largest) largest = AbsFloat(cross);
    if (largest > KALMAN_MAX_COVARIANCE) {
        float scale = KALMAN_MAX_COVARIANCE / largest;
        *p00 *= scale; cross *= scale; *p11 *= scale;
    }
    if (*p00 < KALMAN_MIN_VARIANCE) *p00 = KALMAN_MIN_VARIANCE;
    if (*p11 < KALMAN_MIN_VARIANCE) *p11 = KALMAN_MIN_VARIANCE;
    float product = *p00 * *p11;
    float squared = cross * cross;
    if (squared > product) {
        if (squared > product * 1.0001f + KALMAN_MIN_VARIANCE * KALMAN_MIN_VARIANCE)
            return false;
        cross *= 0.9999f;
    }
    *p01 = cross; *p10 = cross;
    return true;
}

static bool ConfigurationValid(void)
{
    return isfinite(KALMAN_ACCEL_VARIANCE) && KALMAN_ACCEL_VARIANCE >= 0.0f &&
        isfinite(KALMAN_MEASUREMENT_VARIANCE) && KALMAN_MEASUREMENT_VARIANCE > 0.0f &&
        isfinite(KALMAN_INITIAL_ANGLE_VARIANCE) && KALMAN_INITIAL_ANGLE_VARIANCE > 0.0f &&
        isfinite(KALMAN_INITIAL_RATE_VARIANCE) && KALMAN_INITIAL_RATE_VARIANCE > 0.0f &&
        isfinite(KALMAN_INNOVATION_GATE_SIGMA) && KALMAN_INNOVATION_GATE_SIGMA > 0.0f &&
        isfinite(KALMAN_MAX_COVARIANCE) && KALMAN_MAX_COVARIANCE >= 1.0f &&
        isfinite(KALMAN_HOLD_ANGLE_VARIANCE_RATE) && KALMAN_HOLD_ANGLE_VARIANCE_RATE >= 0.0f &&
        isfinite(KALMAN_HOLD_RATE_VARIANCE_RATE) && KALMAN_HOLD_RATE_VARIANCE_RATE >= 0.0f &&
        TARGET_PREDICTION_HORIZON_MS > 0U;
}

void KalmanFilter_Reset(KalmanFilter *filter)
{
    if (filter != NULL) *filter = (KalmanFilter){0};
}

bool KalmanFilter_Init(KalmanFilter *filter, float angle_deg, float rate_dps,
                        uint32_t observation_ms)
{
    if (filter == NULL) return false;
    KalmanFilter_Reset(filter);
    if (!ConfigurationValid() || !isfinite(angle_deg) || !isfinite(rate_dps) ||
        angle_deg < PAN_MIN_DEG || angle_deg > PAN_MAX_DEG) return false;
    *filter = (KalmanFilter){.angle_deg = angle_deg, .rate_dps = BoundRate(rate_dps),
        .p00 = KALMAN_INITIAL_ANGLE_VARIANCE, .p11 = KALMAN_INITIAL_RATE_VARIANCE,
        .observation_ms = observation_ms, .initialized = true};
    return true;
}

bool KalmanFilter_Predict(const KalmanFilter *filter, uint32_t at_ms,
                           KalmanPredictionMode mode, KalmanPrediction *prediction)
{
    if (filter == NULL || prediction == NULL || !filter->initialized ||
        !ConfigurationValid() || !isfinite(filter->angle_deg) || !isfinite(filter->rate_dps) ||
        (mode != KALMAN_PREDICT_MEASUREMENT && mode != KALMAN_PREDICT_COAST)) return false;
    uint32_t elapsed_ms = at_ms - filter->observation_ms;
    if (elapsed_ms > INT32_MAX) return false;
    uint32_t coast_ms = elapsed_ms;
    bool limited = mode == KALMAN_PREDICT_COAST && coast_ms > TARGET_PREDICTION_HORIZON_MS;
    if (limited) coast_ms = TARGET_PREDICTION_HORIZON_MS;
    float dt = (float)coast_ms / 1000.0f;
    float hold_dt = (float)(elapsed_ms - coast_ms) / 1000.0f;
    float dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt2 * dt2;
    float q = KALMAN_ACCEL_VARIANCE;
    KalmanPrediction next = {.angle_deg = BoundAngle(filter->angle_deg + filter->rate_dps * dt),
        .rate_dps = BoundRate(filter->rate_dps), .horizon_limited = limited,
        .p00 = filter->p00 + dt * (filter->p01 + filter->p10) + dt2 * filter->p11 +
               q * dt4 * 0.25f + KALMAN_HOLD_ANGLE_VARIANCE_RATE * hold_dt,
        .p01 = filter->p01 + dt * filter->p11 + q * dt3 * 0.5f,
        .p10 = filter->p10 + dt * filter->p11 + q * dt3 * 0.5f,
        .p11 = filter->p11 + q * dt2 + KALMAN_HOLD_RATE_VARIANCE_RATE * hold_dt};
    if (!isfinite(next.angle_deg) || !isfinite(next.rate_dps) ||
        !Covariance(&next.p00, &next.p01, &next.p10, &next.p11)) return false;
    *prediction = next;
    return true;
}

bool KalmanFilter_Update(KalmanFilter *filter, float measured_deg,
                          uint32_t observation_ms, KalmanPredictionMode mode)
{
    if (filter == NULL || !filter->initialized || !isfinite(measured_deg) ||
        measured_deg < PAN_MIN_DEG || measured_deg > PAN_MAX_DEG) return false;
    uint32_t elapsed_ms = observation_ms - filter->observation_ms;
    if (elapsed_ms == 0U || elapsed_ms > INT32_MAX) return false;
    KalmanPrediction predicted;
    if (!KalmanFilter_Predict(filter, observation_ms, mode, &predicted)) return false;
    float innovation = measured_deg - predicted.angle_deg;
    float variance = predicted.p00 + KALMAN_MEASUREMENT_VARIANCE;
    float sigma = KALMAN_INNOVATION_GATE_SIGMA;
    if (!isfinite(innovation) || !isfinite(variance) || variance <= KALMAN_MIN_VARIANCE ||
        innovation * innovation > sigma * sigma * variance) return false;
    float k0 = predicted.p00 / variance;
    float k1 = predicted.p10 / variance;
    float a = 1.0f - k0;
    KalmanFilter next = *filter;
    next.angle_deg = BoundAngle(predicted.angle_deg + k0 * innovation);
    next.rate_dps = BoundRate(predicted.rate_dps + k1 * innovation);
    /* Joseph form: (I-KH) P- (I-KH)' + K R K', with H=[1,0]. */
    next.p00 = a * a * predicted.p00 + k0 * k0 * KALMAN_MEASUREMENT_VARIANCE;
    next.p01 = a * (predicted.p01 - k1 * predicted.p00) +
               k0 * k1 * KALMAN_MEASUREMENT_VARIANCE;
    next.p10 = a * (predicted.p10 - k1 * predicted.p00) +
               k1 * k0 * KALMAN_MEASUREMENT_VARIANCE;
    next.p11 = predicted.p11 - k1 * (predicted.p01 + predicted.p10) +
               k1 * k1 * predicted.p00 + k1 * k1 * KALMAN_MEASUREMENT_VARIANCE;
    if (!isfinite(next.angle_deg) || !isfinite(next.rate_dps) ||
        !Covariance(&next.p00, &next.p01, &next.p10, &next.p11)) return false;
    next.observation_ms = observation_ms;
    *filter = next;
    return true;
}
