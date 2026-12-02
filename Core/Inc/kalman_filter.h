#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <stdbool.h>
#include <stdint.h>

/* Ordinary measurement updates use the real interval and the CV F/Q model.
 * Blind steering and LOST updates coast for at most 500 ms. Beyond that point
 * their mean is held while uncertainty increases, rather than inventing a long
 * trajectory from old velocity. Both modes retain the real measurement epoch.
 */
typedef enum {
    KALMAN_PREDICT_MEASUREMENT,
    KALMAN_PREDICT_COAST
} KalmanPredictionMode;

typedef struct {
    float angle_deg;
    float rate_dps;
    float p00, p01, p10, p11;
    uint32_t observation_ms;
    bool initialized;
} KalmanFilter;

typedef struct {
    float angle_deg;
    float rate_dps;
    float p00, p01, p10, p11;
    bool horizon_limited;
} KalmanPrediction;

void KalmanFilter_Reset(KalmanFilter *filter);
bool KalmanFilter_Init(KalmanFilter *filter, float angle_deg, float rate_dps,
                        uint32_t observation_ms);
/* Read-only projection; no repeated polling can change the stored estimate. */
bool KalmanFilter_Predict(const KalmanFilter *filter, uint32_t at_ms,
                           KalmanPredictionMode mode, KalmanPrediction *prediction);
/* Normalized innovation gating and Joseph covariance update. Invalid input,
 * duplicate/out-of-order times and rejected innovations leave filter unchanged.
 */
bool KalmanFilter_Update(KalmanFilter *filter, float measured_deg,
                          uint32_t observation_ms, KalmanPredictionMode mode);

#endif
