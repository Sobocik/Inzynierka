#ifndef BACKGROUND_CASES_H
#define BACKGROUND_CASES_H

/* Included by test_system.c after its shared fixtures and CHECK macro.
 * Every assertion exercises the production map / FSM / orientation history.
 */
static SystemInputs BackgroundAssociatedFrame(const MotionHistory *history,
                                               uint32_t now, uint16_t distance,
                                               int16_t radar_speed)
{
    SystemInputs input = Frame(now, 0U, distance, distance, radar_speed);
    input.lidar.measurement_ms = now - LIDAR_TRANSPORT_DELAY_MS;
    uint16_t pan = 0U, tilt = 0U;
    input.lidar.orientation_valid = MotionHistory_Get(history,
        input.lidar.measurement_ms - SERVO_LAG_MS - CONTROL_PERIOD_MS, &pan, &tilt);
    input.lidar.angle_tenths = pan;
    input.lidar.tilt_tenths = tilt;
    input.radar.orientation_valid = input.lidar.orientation_valid;
    input.radar.angle_tenths = pan;
    return input;
}

static bool TestTwoPassMappingModule(void)
{
    BackgroundPoint point;
    BackgroundMap_Init(&map_fixture);
    CHECK(!map_fixture.frozen && !BackgroundMap_IsReady(&map_fixture));
    for (uint32_t frame = 0U; frame < 20U; ++frame)
        BackgroundMap_Observe(&map_fixture, 900U, frame & 1U ? 510U : 500U, 1U, true);
    CHECK(!BackgroundMap_Get(&map_fixture, 900U, &point));
    CHECK(point.confidence == 1U && point.passes[0].samples == 20U);
    CHECK(point.passes[0].minimum_cm == 500U && point.passes[0].maximum_cm == 510U);
    CHECK(point.passes[0].representative_cm == 505U);
    CHECK(BackgroundMap_ConfirmedCount(&map_fixture) == 0U);
    CHECK(!BackgroundMap_IsChange(&map_fixture, 900U, 200U));
    for (uint32_t frame = 0U; frame < 20U; ++frame)
        BackgroundMap_Observe(&map_fixture, 900U, 510U, 2U, true);
    CHECK(!BackgroundMap_Get(&map_fixture, 900U, &point));
    CHECK(point.confidence == 2U && point.passes[1].samples == 20U);
    CHECK(BackgroundMap_ConfirmedCount(&map_fixture) == 0U);
    BackgroundMap_Freeze(&map_fixture);
    CHECK(map_fixture.frozen && BackgroundMap_ConfirmedCount(&map_fixture) == 1U);
    CHECK(BackgroundMap_Get(&map_fixture, 900U, &point));
    CHECK(point.confidence == 2U && point.distance_cm == 508U);
    CHECK(!BackgroundMap_IsReady(&map_fixture)); /* One bin is not a usable sector. */
    return true;
}

static bool TestTwoPassMappingRejectsBadEvidence(void)
{
    BackgroundPoint point;
    BackgroundMap_Init(&map_fixture);
    /* Different representatives across otherwise stable passes. */
    BackgroundMap_Observe(&map_fixture, 100U, 500U, 1U, true);
    BackgroundMap_Observe(&map_fixture, 100U, 516U, 2U, true);
    /* A contradictory valid sample in either pass is not averaged away. */
    BackgroundMap_Observe(&map_fixture, 200U, 500U, 1U, true);
    BackgroundMap_Observe(&map_fixture, 200U, 516U, 1U, true);
    BackgroundMap_Observe(&map_fixture, 200U, 508U, 2U, true);
    BackgroundMap_Observe(&map_fixture, 300U, 508U, 1U, true);
    BackgroundMap_Observe(&map_fixture, 300U, 500U, 2U, true);
    BackgroundMap_Observe(&map_fixture, 300U, 516U, 2U, true);
    /* A missing direction cannot be replaced by repeated samples in the other. */
    for (uint32_t sample = 0U; sample < 30U; ++sample) {
        BackgroundMap_Observe(&map_fixture, 400U, 500U, 1U, true);
        BackgroundMap_Observe(&map_fixture, 500U, 500U, 2U, true);
    }
    BackgroundMap_Observe(&map_fixture, 600U, 500U, 1U, true);
    BackgroundMap_Observe(&map_fixture, 600U, 500U, 2U, true);
    BackgroundMap_Exclude(&map_fixture, 600U, 2U); /* Radar contamination. */
    BackgroundMap_Exclude(&map_fixture, 700U, 1U);
    BackgroundMap_Observe(&map_fixture, 700U, 500U, 1U, true);
    BackgroundMap_Observe(&map_fixture, 700U, 500U, 2U, true);
    BackgroundMap_Observe(&map_fixture, 800U, 500U, 1U, true);
    BackgroundMap_Observe(&map_fixture, 800U, 0U, 2U, true); /* Invalid oriented range. */
    BackgroundMap_Observe(&map_fixture, 800U, 500U, 2U, true);
    BackgroundMap_Observe(&map_fixture, 900U, 500U, 0U, true);
    BackgroundMap_Observe(&map_fixture, 900U, 500U, 3U, true);
    BackgroundMap_Observe(&map_fixture, 1000U, 500U, 1U, false);
    BackgroundMap_Observe(&map_fixture, 1000U, 500U, 2U, true);
    BackgroundMap_Freeze(&map_fixture);
    CHECK(BackgroundMap_ConfirmedCount(&map_fixture) == 0U);
    CHECK(!BackgroundMap_IsReady(&map_fixture));
    for (uint16_t angle = 100U; angle <= 1000U; angle += 100U)
        CHECK(!BackgroundMap_Get(&map_fixture, angle, &point));
    CHECK(map_fixture.points[60].passes[1].excluded);
    CHECK(map_fixture.points[70].passes[0].excluded);
    CHECK(map_fixture.points[80].passes[1].empty_samples == 1U && !map_fixture.points[80].open);
    CHECK(map_fixture.points[90].passes[0].samples == 0U);
    return true;
}

static bool TestFrozenBackgroundAndRemapReset(void)
{
    BackgroundPoint point;
    BackgroundMap_Init(&map_fixture);
    for (uint32_t pass = 1U; pass <= 2U; ++pass)
        for (uint16_t angle = 880U; angle <= 920U; angle += 10U)
            BackgroundMap_Observe(&map_fixture, angle, 500U, pass, true);
    BackgroundMap_Freeze(&map_fixture);
    CHECK(BackgroundMap_IsReady(&map_fixture)); /* Other 176 bins can remain unknown. */
    CHECK(BackgroundMap_ConfirmedCount(&map_fixture) == 5U);
    CHECK(BackgroundMap_IsChange(&map_fixture, 900U, 300U));
    CHECK(!BackgroundMap_IsChange(&map_fixture, 880U, 300U)); /* Missing edge neighbors. */
    for (uint32_t pass = 1U; pass <= 5U; ++pass) {
        BackgroundMap_Observe(&map_fixture, 900U, 300U, pass, true);
        BackgroundMap_Exclude(&map_fixture, 900U, pass);
    }
    BackgroundMap_Freeze(&map_fixture);
    CHECK(BackgroundMap_Get(&map_fixture, 900U, &point) && point.distance_cm == 500U);
    CHECK(BackgroundMap_ConfirmedCount(&map_fixture) == 5U && BackgroundMap_IsReady(&map_fixture));
    BackgroundMap_Init(&map_fixture);
    CHECK(!map_fixture.frozen && BackgroundMap_ConfirmedCount(&map_fixture) == 0U);
    CHECK(!BackgroundMap_Get(&map_fixture, 900U, &point));
    CHECK(point.passes[0].samples == 0U && point.passes[1].samples == 0U);
    return true;
}

static bool TestMappingFsmTwoSweeps(void)
{
    MotionHistory history = {0};
    BackgroundPoint point;
    SystemFsm_Init(&system_fixture, 0U);
    for (uint32_t now = 0U; now <= 20000U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = BackgroundAssociatedFrame(&history, now, 300U, 0);
        SystemFsm_Update(&system_fixture, &input, now);
        MotionHistory_Record(&history, now, system_fixture.status.pan_tenths,
                             system_fixture.status.tilt_tenths);
        CHECK(system_fixture.status.state == SYSTEM_SCAN);
        if (now < 4000U) {
            CHECK(system_fixture.status.map_phase == MAP_POSITIONING);
            CHECK(system_fixture.background[0].confirmed_count == 0U);
        } else if (now < 12000U) {
            CHECK(system_fixture.status.map_phase == MAP_FIRST_SWEEP);
        } else if (now < 20000U) {
            CHECK(system_fixture.status.map_phase == MAP_SECOND_SWEEP);
        }
        if (now < 20000U) {
            CHECK(!system_fixture.background[0].frozen);
            CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background[0]) == 0U);
        }
        if (now == 10000U) {
            CHECK(!BackgroundMap_Get(&system_fixture.background[0], 900U, &point));
            CHECK(point.passes[0].samples > 0U && point.passes[1].samples == 0U);
            CHECK(point.confidence == 1U);
        }
    }
    CHECK(system_fixture.status.map_phase == MAP_FROZEN && system_fixture.background[0].frozen);
    CHECK(system_fixture.status.background_points > 150U && system_fixture.status.background_ready);
    CHECK(BackgroundMap_Get(&system_fixture.background[0], 900U, &point));
    CHECK(point.distance_cm == 300U && point.confidence == 2U);
    CHECK(system_fixture.status.pan_tenths == 0U);
    /* The head continues scanning after the single initial two-leg map. */
    for (uint32_t now = 20020U; now <= 20400U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = BackgroundAssociatedFrame(&history, now, 300U, 0);
        SystemFsm_Update(&system_fixture, &input, now);
        MotionHistory_Record(&history, now, system_fixture.status.pan_tenths,
                             system_fixture.status.tilt_tenths);
    }
    CHECK(system_fixture.status.state == SYSTEM_SCAN && system_fixture.status.pan_tenths > 0U);
    CHECK(system_fixture.background[0].frozen);
    return true;
}

static bool TestMappingFsmContamination(void)
{
    for (uint32_t mode = 0U; mode < 4U; ++mode) {
        MotionHistory history = {0};
        BackgroundPoint point;
        SystemFsm_Init(&system_fixture, 0U);
        for (uint32_t now = 0U; now <= 20000U; now += CONTROL_PERIOD_MS) {
            SystemInputs input = BackgroundAssociatedFrame(&history, now, 300U, mode == 0U ? 30 : 0);
            uint32_t first_leg_receive_end = 12000U + LIDAR_TRANSPORT_DELAY_MS +
                                            SERVO_LAG_MS + CONTROL_PERIOD_MS;
            if (mode == 1U && now < first_leg_receive_end) input.lidar.valid = false;
            if (mode == 2U && now < first_leg_receive_end) input.lidar.orientation_valid = false;
            if (mode == 3U) input.lidar.has_sample = false;
            SystemFsm_Update(&system_fixture, &input, now);
            MotionHistory_Record(&history, now, system_fixture.status.pan_tenths,
                                 system_fixture.status.tilt_tenths);
            CHECK(system_fixture.status.state == SYSTEM_SCAN); /* No detection while mapping. */
        }
        CHECK(system_fixture.background[0].frozen && system_fixture.status.map_phase == MAP_FROZEN);
        CHECK(!BackgroundMap_Get(&system_fixture.background[0], 900U, &point));
        CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background[0]) == 0U);
        CHECK(!system_fixture.status.background_ready && !system_fixture.status.target_valid);
        if (mode == 0U) CHECK(point.passes[0].excluded || point.passes[1].excluded);
        /* No return in one leg, a wall in the other: neither surface nor open. */
        if (mode == 1U) CHECK(point.passes[0].empty_samples > 0U && !point.passes[0].excluded &&
                              !point.open);
        if (mode >= 2U) CHECK(point.passes[0].samples == 0U);
    }
    return true;
}

static bool TestMappingDelayedReversal(void)
{
    BackgroundPoint point;
    SystemFsm_Init(&system_fixture, 0U);
    for (uint32_t now = 0U; now <= 12000U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = {0};
        SystemFsm_Update(&system_fixture, &input, now);
    }
    SystemInputs delayed = Frame(12020U, 1778U, 300U, 300U, 0);
    delayed.lidar.measurement_ms = 11980U; /* Command at11900: still first sweep. */
    SystemFsm_Update(&system_fixture, &delayed, 12020U);
    CHECK(!BackgroundMap_Get(&system_fixture.background[0], 1778U, &point));
    CHECK(point.passes[0].samples == 1U && point.passes[1].samples == 0U);
    SystemInputs second = Frame(12200U, 1778U, 300U, 300U, 0);
    second.lidar.measurement_ms = 12180U; /* Command at12100: return sweep. */
    SystemFsm_Update(&system_fixture, &second, 12200U);
    CHECK(!BackgroundMap_Get(&system_fixture.background[0], 1778U, &point));
    CHECK(point.passes[0].samples == 1U && point.passes[1].samples == 1U);
    for (uint32_t now = 12220U; now <= 20000U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = {0};
        SystemFsm_Update(&system_fixture, &input, now);
    }
    CHECK(BackgroundMap_Get(&system_fixture.background[0], 1778U, &point));
    CHECK(point.distance_cm == 300U && BackgroundMap_ConfirmedCount(&system_fixture.background[0]) == 1U);
    return true;
}

static bool TestMappingManualRemap(void)
{
    MotionHistory history = {0};
    BackgroundPoint point;
    SystemFsm_Init(&system_fixture, 0U);
    for (uint32_t now = 0U; now <= 24000U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = BackgroundAssociatedFrame(&history, now, 300U, 0);
        SystemFsm_Update(&system_fixture, &input, now);
        MotionHistory_Record(&history, now, system_fixture.status.pan_tenths,
                             system_fixture.status.tilt_tenths);
    }
    CHECK(system_fixture.background[0].frozen);
    CHECK(BackgroundMap_Get(&system_fixture.background[0], 900U, &point) && point.distance_cm == 300U);
    SystemFsm_RequestBackgroundRemap(&system_fixture);
    CHECK(system_fixture.remap_requested && system_fixture.background[0].frozen);
    for (uint32_t now = 24020U; now <= 36000U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = BackgroundAssociatedFrame(&history, now, 300U, 0);
        SystemFsm_Update(&system_fixture, &input, now);
        MotionHistory_Record(&history, now, system_fixture.status.pan_tenths,
                             system_fixture.status.tilt_tenths);
        if (now < 36000U) CHECK(system_fixture.background[0].frozen);
    }
    CHECK(!system_fixture.remap_requested && !system_fixture.background[0].frozen);
    CHECK(system_fixture.status.map_phase == MAP_FIRST_SWEEP && system_fixture.status.pan_tenths == 0U);
    CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background[0]) == 0U);
    for (uint32_t now = 36020U; now <= 52000U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = BackgroundAssociatedFrame(&history, now, 600U, 0);
        SystemFsm_Update(&system_fixture, &input, now);
        MotionHistory_Record(&history, now, system_fixture.status.pan_tenths,
                             system_fixture.status.tilt_tenths);
        CHECK(system_fixture.status.state == SYSTEM_SCAN);
    }
    CHECK(system_fixture.background[0].frozen && system_fixture.status.map_phase == MAP_FROZEN);
    CHECK(BackgroundMap_Get(&system_fixture.background[0], 900U, &point) && point.distance_cm == 600U);
    CHECK(system_fixture.status.background_ready);
    return true;
}

/* A direction with no LiDAR return in both legs (e.g. nothing within 12 m)
 * is mapped as open space; a later in-range return there is a change. */
static bool TestOpenSpaceMapping(void)
{
    BackgroundMap_Init(&map_fixture);
    for (uint32_t pass = 1U; pass <= 2U; ++pass) {
        for (uint16_t angle = 800U; angle <= 1000U; angle += 10U)
            BackgroundMap_ObserveEmpty(&map_fixture, angle, pass);
        for (uint16_t angle = 1010U; angle <= 1100U; angle += 10U)
            BackgroundMap_Observe(&map_fixture, angle, 500U, pass, true);
    }
    BackgroundMap_Observe(&map_fixture, 700U, 1300U, 1U, true); /* Out of range. */
    BackgroundMap_Observe(&map_fixture, 700U, 0U, 2U, true);
    BackgroundMap_ObserveEmpty(&map_fixture, 600U, 1U);
    BackgroundMap_ObserveEmpty(&map_fixture, 600U, 2U);
    BackgroundMap_Exclude(&map_fixture, 600U, 2U);          /* Radar motion. */
    BackgroundMap_ObserveEmpty(&map_fixture, 500U, 1U);     /* Second leg missing. */
    BackgroundMap_ObserveEmpty(&map_fixture, 400U, 1U);
    BackgroundMap_Observe(&map_fixture, 400U, 500U, 2U, true);
    CHECK(!BackgroundMap_IsOpen(&map_fixture, 900U));       /* Not before Freeze. */
    BackgroundMap_Freeze(&map_fixture);
    CHECK(BackgroundMap_OpenCount(&map_fixture) == 22U);
    CHECK(BackgroundMap_ConfirmedCount(&map_fixture) == 10U);
    CHECK(BackgroundMap_IsOpen(&map_fixture, 900U) && BackgroundMap_IsOpen(&map_fixture, 700U));
    CHECK(!BackgroundMap_IsOpen(&map_fixture, 600U) && !BackgroundMap_IsOpen(&map_fixture, 500U));
    CHECK(!BackgroundMap_IsOpen(&map_fixture, 400U) && !BackgroundMap_IsOpen(&map_fixture, 1050U));
    BackgroundPoint point;
    CHECK(!BackgroundMap_Get(&map_fixture, 900U, &point) && point.open);
    CHECK(BackgroundMap_IsReady(&map_fixture));
    /* A person appears where nothing was before. */
    CHECK(BackgroundMap_IsChange(&map_fixture, 900U, 400U));
    CHECK(BackgroundMap_IsChange(&map_fixture, 900U, BACKGROUND_OPEN_MAX_CM));
    CHECK(!BackgroundMap_IsChange(&map_fixture, 900U, BACKGROUND_OPEN_MAX_CM + 1U));
    CHECK(!BackgroundMap_IsChange(&map_fixture, 900U, 0U));
    /* Edge of open space next to a wall at 5 m: the wall explains 5 m only. */
    CHECK(!BackgroundMap_IsChange(&map_fixture, 1000U, 500U));
    CHECK(BackgroundMap_IsChange(&map_fixture, 1000U, 300U));
    CHECK(BackgroundMap_IsChange(&map_fixture, 1020U, 300U));
    /* Next to unknown bins (radar-contaminated, one leg, mixed) no decision. */
    CHECK(!BackgroundMap_IsChange(&map_fixture, 800U, 300U));
    CHECK(!BackgroundMap_IsChange(&map_fixture, 600U, 300U));
    BackgroundMap_Init(&map_fixture);
    CHECK(BackgroundMap_OpenCount(&map_fixture) == 0U && !BackgroundMap_IsOpen(&map_fixture, 900U));
    return true;
}

/* Real mapping sweeps with no LiDAR return anywhere: the whole range is
 * open space, the map is usable and nothing is invented as a surface. */
static bool TestMappingFsmOpenSpace(void)
{
    MotionHistory history = {0};
    SystemFsm_Init(&system_fixture, 0U);
    for (uint32_t now = 0U; now <= 20000U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = BackgroundAssociatedFrame(&history, now, 0U, 0);
        input.lidar.valid = false;
        SystemFsm_Update(&system_fixture, &input, now);
        MotionHistory_Record(&history, now, system_fixture.status.pan_tenths,
                             system_fixture.status.tilt_tenths);
        CHECK(system_fixture.status.state == SYSTEM_SCAN);
    }
    CHECK(system_fixture.status.map_phase == MAP_FROZEN);
    CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background[0]) == 0U);
    CHECK(BackgroundMap_OpenCount(&system_fixture.background[0]) > 150U);
    CHECK(system_fixture.status.background_ready);
    CHECK(BackgroundMap_IsOpen(&system_fixture.background[0], 900U));
    return true;
}

static void OpenBackgroundScan(void)
{
    SystemFsm_Init(&system_fixture, 0U);
    BackgroundMap_Init(&system_fixture.background[0]);
    for (uint32_t pass = 1U; pass <= BACKGROUND_CONFIRM_PASSES; ++pass)
        for (uint16_t angle = 0U; angle <= 1800U; angle += 10U)
            BackgroundMap_ObserveEmpty(&system_fixture.background[0], angle, pass);
    BackgroundMap_Freeze(&system_fixture.background[0]);
    system_fixture.status.map_phase = MAP_FROZEN;
    for (uint32_t now = 0U; now <= 8000U; now += CONTROL_PERIOD_MS) {
        SystemInputs empty = {0};
        SystemFsm_Update(&system_fixture, &empty, now);
    }
}

static SystemInputs LidarOnlyFrame(uint32_t now, uint16_t angle, uint16_t distance)
{
    SystemInputs input = Frame(now, angle, distance, 0U, 0);
    input.radar.has_sample = false;
    if (distance == 0U) input.lidar.valid = false;
    return input;
}

/* A person in a direction that was empty during mapping starts VERIFY and
 * then a LiDAR search, but only after a coherent run of returns. */
static bool TestOpenSpaceDetection(void)
{
    OpenBackgroundScan();
    uint32_t now = 8000U;
    for (uint32_t frame = 1U; frame < EVENT_OPEN_CONFIRM_SAMPLES; ++frame) {
        now += CONTROL_PERIOD_MS;
        SystemInputs input = LidarOnlyFrame(now, 900U, 400U);
        SystemFsm_Update(&system_fixture, &input, now);
        CHECK(system_fixture.status.state == SYSTEM_SCAN);
    }
    now += CONTROL_PERIOD_MS;
    SystemInputs input = LidarOnlyFrame(now, 900U, 405U);
    SystemFsm_Update(&system_fixture, &input, now);
    CHECK(system_fixture.status.state == SYSTEM_VERIFY);
    CHECK(system_fixture.status.verify_trigger == VERIFY_SOURCE_LIDAR);
    CHECK(system_fixture.event_lidar_angle == 900U && system_fixture.event_lidar_distance == 405U);
    VerificationWindow(&system_fixture, false, 300U, 0);
    CHECK(system_fixture.status.classification == OBJECT_SEARCH_LIDAR);
    CHECK(system_fixture.status.state == SYSTEM_ACQUIRE);
    return true;
}

/* Single spurious returns, incoherent ranges and returns beyond
 * BACKGROUND_OPEN_MAX_CM in empty space must not start an event. */
static bool TestOpenSpaceRejectsNoise(void)
{
    static const uint16_t pattern[] = {400U, 0U, 650U, 0U, 0U, 300U, 700U, 350U, 800U,
                                       420U, 900U, 500U, 1100U, 1150U, 1100U, 1150U,
                                       1100U, 1150U, 0U};
    OpenBackgroundScan();
    uint32_t now = 8000U;
    for (uint32_t repeat = 0U; repeat < 3U; ++repeat) {
        for (uint32_t i = 0U; i < sizeof(pattern) / sizeof(pattern[0]); ++i) {
            now += CONTROL_PERIOD_MS;
            SystemInputs input = LidarOnlyFrame(now, 900U, pattern[i]);
            SystemFsm_Update(&system_fixture, &input, now);
            CHECK(system_fixture.status.state == SYSTEM_SCAN);
        }
    }
    return true;
}

#endif
