/* TILT levels: full PAN scan per level, background map matrix, LOCALIZE
 * across levels. Pure logic, no hardware. Native run:
 *   gcc -std=c11 -ICore/Inc tests/test_tilt_probe.c Core/Src/{scan_motion,motion_history,
 *       background_map,object_detection,target_tracking,kalman_filter,system_fsm}.c -lm
 */
#include <stdio.h>
#include "system_fsm.h"
#include "motion_history.h"

static SystemFsm f;
static MotionHistory history;
static int failures;
static const uint16_t levels[TILT_LEVEL_COUNT] = TILT_LEVELS_TENTHS;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); failures++; } } while (0)

/* Background differs per level: e.g. a wall at 8 m on top, ground closer
 * the lower the head looks. */
static uint16_t Background(uint16_t tilt)
{
    if (tilt >= levels[0] - 20U) return 800U;
    if (tilt >= levels[1] - 20U) return 500U;
    return 250U;
}
static int LevelOf(uint16_t tilt)
{
    for (int i = 0; i < (int)TILT_LEVEL_COUNT; ++i)
        if (tilt + 20U >= levels[i] && tilt <= levels[i] + 20U) return i;
    return -1;
}

typedef struct { uint32_t from, to; int level; } Visible; /* person at PAN 90 deg, 150 cm */
static uint16_t World(const Visible *v, int count, uint32_t now, uint16_t pan, uint16_t tilt)
{
    for (int i = 0; i < count; ++i)
        if (now >= v[i].from && now < v[i].to && LevelOf(tilt) == v[i].level &&
            pan >= 880U && pan <= 920U) return 150U;
    return Background(tilt);
}

typedef struct {
    bool frozen_all, tracked[TILT_LEVEL_COUNT];
    uint32_t mapped_ms;
    bool tilt_jump, scanned[TILT_LEVEL_COUNT];
} Trace;

static void Run(const Visible *v, int count, uint32_t end, Trace *t)
{
    *t = (Trace){0};
    SystemFsm_Init(&f, 0U);
    history = (MotionHistory){0};
    SystemState previous = f.status.state;
    for (uint32_t now = CONTROL_PERIOD_MS; now < end; now += CONTROL_PERIOD_MS) {
        SystemInputs in = {0};
        uint32_t measured = now - LIDAR_TRANSPORT_DELAY_MS;
        in.lidar.has_sample = true; in.lidar.valid = true;
        in.lidar.received_ms = now; in.lidar.measurement_ms = measured;
        in.lidar.orientation_valid = MotionHistory_Get(&history,
            measured - SERVO_LAG_MS - CONTROL_PERIOD_MS,
            &in.lidar.angle_tenths, &in.lidar.tilt_tenths);
        in.lidar.distance_cm = in.lidar.orientation_valid ?
            World(v, count, now, in.lidar.angle_tenths, in.lidar.tilt_tenths) : 600U;
        uint16_t previous_tilt = f.status.tilt_tenths;
        SystemFsm_Update(&f, &in, now);
        MotionHistory_Record(&history, now, f.status.pan_tenths, f.status.tilt_tenths);
        uint16_t step = previous_tilt > f.status.tilt_tenths ?
            previous_tilt - f.status.tilt_tenths : f.status.tilt_tenths - previous_tilt;
        if (step > TILT_MAX_SPEED_TENTHS_S * CONTROL_PERIOD_MS * 2U / 1000U) t->tilt_jump = true;
        int level = LevelOf(f.status.tilt_tenths);
        if (f.status.state == SYSTEM_SCAN && level >= 0) t->scanned[level] = true;
        if (f.status.state == SYSTEM_TRACK && level >= 0) t->tracked[level] = true;
        bool all = true;
        for (unsigned i = 0; i < TILT_LEVEL_COUNT; ++i) all = all && f.background[i].frozen;
        if (all && !t->frozen_all) { t->frozen_all = true; t->mapped_ms = now; }
        if (f.status.state != previous) {
            printf("    t=%6.2f s %-8s PAN=%5.1f TILT=%4.1f\n", now / 1000.0,
                   SystemFsm_StateName(f.status.state), f.status.pan_tenths / 10.0,
                   f.status.tilt_tenths / 10.0);
            previous = f.status.state;
        }
    }
}

int main(void)
{
    Trace t;
    printf("1) empty scene: every level scanned and mapped\n");
    Run(NULL, 0, 80000U, &t);
    CHECK(t.frozen_all && !t.tilt_jump);
    for (unsigned i = 0; i < TILT_LEVEL_COUNT; ++i) {
        BackgroundPoint p;
        CHECK(t.scanned[i]);
        CHECK(BackgroundMap_Get(&f.background[i], 900U, &p) && p.distance_cm == Background(levels[i]));
        CHECK(BackgroundMap_ConfirmedCount(&f.background[i]) >= 179U); /* 0-1 deg missing as before */
    }
    CHECK(f.status.state == SYSTEM_SCAN);
    printf("   map matrix ready after %.1f s\n", t.mapped_ms / 1000.0);

    printf("2) person seen only at the lowest level is found by that level's scan\n");
    const Visible low[] = {{60000U, 200000U, (int)TILT_LEVEL_COUNT - 1}};
    Run(low, 1, 140000U, &t);
    CHECK(t.tracked[TILT_LEVEL_COUNT - 1] && f.status.state == SYSTEM_TRACK);
    CHECK(f.status.tilt_tenths == levels[TILT_LEVEL_COUNT - 1] && !t.tilt_jump);

    printf("3) person moves from level 0 to level 1: LOCALIZE finds it one level lower\n");
    const Visible move[] = {{55000U, 75000U, 0}, {72000U, 200000U, 1}};
    Run(move, 2, 110000U, &t);
    CHECK(t.tracked[0] && t.tracked[1] && f.status.state == SYSTEM_TRACK);
    CHECK(f.status.tilt_tenths == levels[1]);

    printf("4) person leaves: LOST, then SCAN continues on the scan level\n");
    const Visible leave[] = {{55000U, 75000U, 0}};
    Run(leave, 1, 140000U, &t);
    CHECK(t.tracked[0] && f.status.state == SYSTEM_SCAN && !t.tilt_jump);
    CHECK(f.status.tilt_tenths == levels[f.scan_level] || f.level_change_pending || f.resume_pending);

    printf("TILT tests: %s (%d failures)\n", failures ? "FAILED" : "passed", failures);
    return failures ? 1 : 0;
}
