/* TILT rows: background map matrix (23 rows x 181 PAN bins), zigzag mapping,
 * patrol of the middle row, radar search through the rows, LOCALIZE across
 * rows. Pure logic, no hardware. Native run:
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

/* Background changes slowly with TILT (e.g. ground further away higher up). */
static uint16_t Background(uint16_t tilt) { return (uint16_t)(300U + tilt); }

typedef struct {
    uint32_t from, to;      /* visible to the LiDAR in this time window */
    uint16_t tilt_lo, tilt_hi; /* ...between these TILT angles (tenths) */
    bool radar;             /* radar reports motion at 150 cm meanwhile */
} Person;

static uint16_t World(const Person *p, int count, uint32_t now, uint16_t pan, uint16_t tilt)
{
    for (int i = 0; i < count; ++i)
        if (now >= p[i].from && now < p[i].to && tilt >= p[i].tilt_lo &&
            tilt <= p[i].tilt_hi && pan >= 880U && pan <= 920U) return 150U;
    return Background(tilt);
}

typedef struct {
    uint32_t mapped_ms, track_ms;
    bool tilt_jump;
    uint16_t track_tilt;
} Trace;

static uint16_t RowTilt(unsigned row) { return (uint16_t)(TILT_ROW_FIRST_TENTHS + row * TILT_ROW_STEP_TENTHS); }

static void Run(const Person *p, int count, uint32_t end, Trace *t, bool verbose)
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
            World(p, count, now, in.lidar.angle_tenths, in.lidar.tilt_tenths) : 600U;
        for (int i = 0; i < count; ++i) {
            if (p[i].radar && now >= p[i].from && now < p[i].to) {
                in.radar = (SystemRadar){.received_ms = now - now % 100U, .has_sample = true,
                    .present = true, .distance_valid = true, .speed_valid = true,
                    .distance_cm = 150U, .speed_cms = 100};
            }
        }
        uint16_t previous_tilt = f.status.tilt_tenths;
        SystemFsm_Update(&f, &in, now);
        MotionHistory_Record(&history, now, f.status.pan_tenths, f.status.tilt_tenths);
        uint16_t step = previous_tilt > f.status.tilt_tenths ?
            previous_tilt - f.status.tilt_tenths : f.status.tilt_tenths - previous_tilt;
        if (step > TILT_MAX_SPEED_TENTHS_S * CONTROL_PERIOD_MS * 2U / 1000U) t->tilt_jump = true;
        if (!t->mapped_ms && f.rows_mapped == (1UL << TILT_ROW_COUNT) - 1U) t->mapped_ms = now;
        if (f.status.state == SYSTEM_TRACK && !t->track_ms) {
            t->track_ms = now; t->track_tilt = f.status.tilt_tenths;
        }
        if (verbose && f.status.state != previous) {
            printf("    t=%6.1f s %-8s PAN=%5.1f TILT=%4.1f\n", now / 1000.0,
                   SystemFsm_StateName(f.status.state), f.status.pan_tenths / 10.0,
                   f.status.tilt_tenths / 10.0);
        }
        previous = f.status.state;
    }
}

int main(void)
{
    Trace t;
    printf("1) empty scene: all %u rows mapped by zigzag, then patrol at 22.5 deg\n",
           (unsigned)TILT_ROW_COUNT);
    Run(NULL, 0, 230000U, &t, false);
    CHECK(t.mapped_ms > 0U && !t.tilt_jump);
    for (unsigned row = 0; row < TILT_ROW_COUNT; ++row) {
        CHECK(f.rows[row][90] == Background(RowTilt(row)));
        unsigned known = 0;
        for (unsigned bin = 0; bin < BACKGROUND_BINS; ++bin) known += f.rows[row][bin] != 0U;
        CHECK(known >= 175U);
    }
    CHECK(f.status.state == SYSTEM_SCAN && f.level == TILT_PATROL_ROW &&
          f.status.tilt_tenths == 225U);
    printf("   map matrix ready after %.1f s, patrol TILT %.1f deg\n",
           t.mapped_ms / 1000.0, f.status.tilt_tenths / 10.0);

    printf("2) person at patrol height is found by the patrol\n");
    const Person mid[] = {{200000U, 400000U, 200U, 250U, false}};
    Run(mid, 1, 260000U, &t, true);
    CHECK(t.track_ms > 200000U && t.track_tilt == 225U && f.status.state == SYSTEM_TRACK);

    printf("3) person only low (0-5 deg) and moving: radar search finds it\n");
    const Person low[] = {{200000U, 600000U, 0U, 50U, true}};
    Run(low, 1, 500000U, &t, true);
    CHECK(t.track_ms > 200000U && t.track_tilt <= 50U && !t.tilt_jump);

    printf("4) same person, no radar: patrol alone does not see it\n");
    const Person low_quiet[] = {{200000U, 600000U, 0U, 50U, false}};
    Run(low_quiet, 1, 500000U, &t, false);
    CHECK(t.track_ms == 0U && f.status.state == SYSTEM_SCAN);

    printf("5) person moves up from 22.5 to ~26.5 deg: LOCALIZE checks rows above/below\n");
    const Person climb[] = {{200000U, 230000U, 200U, 250U, false},
                            {226000U, 400000U, 260U, 270U, false}};
    Run(climb, 2, 270000U, &t, true);
    CHECK(f.status.state == SYSTEM_TRACK && f.status.tilt_tenths == 265U);

    printf("6) radar motion while mapping: the row is mapped again\n");
    const Person walker[] = {{5000U, 12000U, 900U, 900U, true}}; /* invisible to LiDAR */
    Run(walker, 1, 230000U, &t, false);
    printf("   map matrix ready after %.1f s\n", t.mapped_ms / 1000.0);
    CHECK(t.mapped_ms > 0U);

    printf("TILT tests: %s (%d failures)\n", failures ? "FAILED" : "passed", failures);
    return failures ? 1 : 0;
}
