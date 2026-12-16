/* TILT probe points in LOCALIZE (pure logic, no hardware).
 * Native run:
 *   gcc -std=c11 -ICore/Inc tests/test_tilt_probe.c Core/Src/{scan_motion,motion_history,
 *       background_map,object_detection,target_tracking,kalman_filter,system_fsm}.c -lm
 */
#include <stdio.h>
#include "system_fsm.h"
#include "motion_history.h"

static SystemFsm f;
static MotionHistory history;
static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); failures++; } } while (0)

/* scenario 0: person gone, 1: visible only at the UP point, 2: only DOWN. */
static uint16_t World(int scenario, uint32_t now, uint16_t pan, uint16_t tilt)
{
    bool bearing = pan >= 880U && pan <= 920U;
    if (scenario == 1 && now < 30000U && bearing && tilt >= TILT_PROBE_UP_TENTHS - 20U) return 300U;
    if (scenario == 2 && bearing && tilt <= TILT_PROBE_DOWN_TENTHS + 20U) return 300U;
    return 600U;
}

static void Run(int scenario, uint32_t end, SystemState *final_state, bool *tracked_off_level,
                uint16_t *min_tilt, uint16_t *max_tilt)
{
    SystemFsm_Init(&f, 0U);
    history = (MotionHistory){0};
    BackgroundMap_Init(&f.background);
    for (uint32_t pass = 1U; pass <= BACKGROUND_CONFIRM_PASSES; ++pass)
        for (uint16_t angle = 0U; angle <= 1800U; angle += 10U)
            BackgroundMap_Observe(&f.background, angle, 600U, pass, true);
    BackgroundMap_Freeze(&f.background);
    f.status.map_phase = MAP_FROZEN;

    /* Start in TRACK at 90 deg PAN, scan level TILT, target at 300 cm. */
    uint32_t now = 10000U;
    f.status.pan_tenths = 900U; f.frozen_angle = 900U; f.saved_scan_angle = 900U;
    for (uint32_t t = now - 2000U; t <= now; t += CONTROL_PERIOD_MS)
        MotionHistory_Record(&history, t, 900U, TILT_START_DEG_TENTHS);
    TargetObservation_t seed = {.valid = true, .evidence = true, .angle_tenths = 900U,
        .distance_cm = 300U, .received_ms = now, .pass_id = 1U};
    (void)TargetTracking_Seed(&f.target, &seed, now, 0, false);
    f.status.state = SYSTEM_TRACK; f.entered_ms = now; f.last_update_ms = now;
    f.last_lidar_ms = now; f.have_lidar = true; f.track_settle_until_ms = now - 1000U;

    *tracked_off_level = false;
    *min_tilt = *max_tilt = TILT_START_DEG_TENTHS;
    for (now += CONTROL_PERIOD_MS; now < end; now += CONTROL_PERIOD_MS) {
        SystemInputs in = {0};
        uint32_t measured = now - LIDAR_TRANSPORT_DELAY_MS;
        in.lidar.has_sample = true; in.lidar.valid = true;
        in.lidar.received_ms = now; in.lidar.measurement_ms = measured;
        in.lidar.orientation_valid = MotionHistory_Get(&history,
            measured - SERVO_LAG_MS - CONTROL_PERIOD_MS,
            &in.lidar.angle_tenths, &in.lidar.tilt_tenths);
        in.lidar.distance_cm = in.lidar.orientation_valid ?
            World(scenario, now, in.lidar.angle_tenths, in.lidar.tilt_tenths) : 600U;
        uint16_t previous_tilt = f.status.tilt_tenths;
        SystemFsm_Update(&f, &in, now);
        MotionHistory_Record(&history, now, f.status.pan_tenths, f.status.tilt_tenths);
        /* TILT never jumps: at most TILT_MAX_SPEED per control period. */
        uint16_t step = previous_tilt > f.status.tilt_tenths ?
            previous_tilt - f.status.tilt_tenths : f.status.tilt_tenths - previous_tilt;
        CHECK(step <= TILT_MAX_SPEED_TENTHS_S * CONTROL_PERIOD_MS * 2U / 1000U);
        if (f.status.state == SYSTEM_TRACK && f.status.tilt_tenths != TILT_START_DEG_TENTHS)
            *tracked_off_level = true;
        if (f.status.state == SYSTEM_SCAN) CHECK(f.status.tilt_tenths == TILT_START_DEG_TENTHS ||
                                                 f.resume_pending);
        if (f.status.tilt_tenths < *min_tilt) *min_tilt = f.status.tilt_tenths;
        if (f.status.tilt_tenths > *max_tilt) *max_tilt = f.status.tilt_tenths;
    }
    *final_state = f.status.state;
}

int main(void)
{
    SystemState state; bool off_level; uint16_t lo, hi;

    /* Nobody anywhere: both probe points are checked, then LOST and SCAN. */
    Run(0, 70000U, &state, &off_level, &lo, &hi);
    CHECK(lo == TILT_PROBE_DOWN_TENTHS && hi == TILT_PROBE_UP_TENTHS);
    CHECK(!off_level && state == SYSTEM_SCAN && f.status.tilt_tenths == TILT_START_DEG_TENTHS);

    /* Person visible only at the UP point: TRACK holds that TILT. */
    Run(1, 29000U, &state, &off_level, &lo, &hi);
    CHECK(state == SYSTEM_TRACK && f.status.tilt_tenths == TILT_PROBE_UP_TENTHS);
    CHECK(f.status.pan_tenths == 900U);

    /* ...and when the person leaves, the head returns to the scan level. */
    Run(1, 70000U, &state, &off_level, &lo, &hi);
    CHECK(off_level && state == SYSTEM_SCAN && f.status.tilt_tenths == TILT_START_DEG_TENTHS);

    /* Person visible only at the DOWN point. */
    Run(2, 40000U, &state, &off_level, &lo, &hi);
    CHECK(state == SYSTEM_TRACK && f.status.tilt_tenths == TILT_PROBE_DOWN_TENTHS);

    printf("TILT probe tests: %s (%d failures)\n", failures ? "FAILED" : "passed", failures);
    return failures ? 1 : 0;
}
