/* Portable tests of production C modules; no HAL, UART, RTOS or servo hardware.
 * No stdio / abort is needed by the bare-metal ARM emulator runner.
 * main returns the number of failed cases; exported counters identify failures.
 */
#include "system_fsm.h"
#include "motion_history.h"
#include "sensor_protocol.h"
#include <stddef.h>
uint32_t test_cases, test_failures, test_failure_bitmap;
uint32_t test_failure_line;
const char *test_failure_name;
#define CHECK(condition) do { if (!(condition)) { test_failure_line = __LINE__; return false; } } while (0)

/* Static storage keeps the bare-metal test runner's stack requirements small. */
static SystemFsm system_fixture;
static BackgroundMap_t map_fixture;

static SystemInputs Frame(uint32_t now, uint16_t angle, uint16_t lidar_cm,
                           uint16_t radar_cm, int16_t radar_speed)
{
    SystemInputs input = {
        .lidar = {.received_ms = now, .measurement_ms = now,
            .distance_cm = lidar_cm, .angle_tenths = angle,
            .has_sample = true, .valid = true, .orientation_valid = true},
        .radar = {.received_ms = now, .distance_cm = radar_cm, .speed_cms = radar_speed,
            .has_sample = true, .present = true, .distance_valid = true, .speed_valid = true},
    };
    return input;
}

static uint16_t Difference(uint16_t first, uint16_t second)
{
    return first > second ? first - second : second - first;
}

static bool TriggerRadarVerification(SystemFsm *fsm)
{
    SystemFsm_Init(fsm, 0U);
    for (uint32_t now = 0U; now < 5000U; now += CONTROL_PERIOD_MS) {
        SystemInputs empty = {0};
        SystemFsm_Update(fsm, &empty, now);
    }
    for (uint32_t frame = 0U; frame < EVENT_CONFIRM_SAMPLES; ++frame) {
        uint32_t now = 5000U + frame * CONTROL_PERIOD_MS;
        SystemInputs input = Frame(now, fsm->status.pan_tenths, 300U, 300U, 30);
        SystemFsm_Update(fsm, &input, now);
    }
    return fsm->status.state == SYSTEM_VERIFY;
}

/* Run one complete post-settling verification window. Each frame has a new
 * timestamp. Keep the narrow LiDAR beam fixed at the frozen commanded angle.
 */
static void VerificationWindow(SystemFsm *fsm, bool approaching,
                                 uint16_t radar_cm, int16_t speed)
{
    uint32_t event_time = fsm->entered_ms;
    for (uint32_t sample = 0U; sample <= VERIFY_DURATION_MS / 100U; ++sample) {
        uint32_t now = event_time + SERVO_SETTLE_MS + sample * 100U;
        uint16_t distance = approaching ? (uint16_t)(400U - sample * 6U) : 300U;
        SystemInputs input = Frame(now, fsm->frozen_angle, distance, radar_cm, speed);
        SystemFsm_Update(fsm, &input, now);
    }
}

/* Requested scenario 1: preserve the original 8 s scan in both directions. */
static bool TestScan(void)
{
    ScanMotion motion;
    ScanMotion_Init(&motion, 0U);
    ScanMotion_Update(&motion, 4000U);
    CHECK(motion.phase == TOWER_SCAN_FORWARD && motion.pulse_us == PAN_PWM_MIN_US);
    ScanMotion_Update(&motion, 8000U);
    CHECK(motion.pulse_us == PAN_PWM_CENTER_US);
    ScanMotion_Update(&motion, 12000U);
    CHECK(motion.phase == TOWER_SCAN_BACKWARD && motion.pulse_us == PAN_PWM_MAX_US);
    ScanMotion_Update(&motion, 16000U);
    CHECK(motion.pulse_us == PAN_PWM_CENTER_US);
    ScanMotion_Update(&motion, 20000U);
    CHECK(motion.phase == TOWER_SCAN_FORWARD && motion.pulse_us == PAN_PWM_MIN_US);

    SystemFsm_Init(&system_fixture, 0U);
    for (uint32_t now = 0U; now <= 20000U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = {0};
        SystemFsm_Update(&system_fixture, &input, now);
        CHECK(system_fixture.status.state == SYSTEM_SCAN);
        if (now == 4000U || now == 20000U) CHECK(system_fixture.status.pan_tenths == 0U);
        if (now == 8000U || now == 16000U) CHECK(system_fixture.status.pan_tenths == 900U);
        if (now == 12000U) CHECK(system_fixture.status.pan_tenths == 1800U);
    }
    return true;
}

/* Scenario 2: a stable pot and fresh quiet radar -> probable STATIC; one
 * verification must not promote the pot into permanent background immediately.
 */
static bool TestStaticPot(void)
{
    CHECK(TriggerRadarVerification(&system_fixture));
    VerificationWindow(&system_fixture, false, 300U, 0);
    CHECK(system_fixture.status.classification == OBJECT_STATIC);
    CHECK(system_fixture.status.state == SYSTEM_SCAN);
    CHECK(!system_fixture.status.target_valid);
    CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background) == 0U);
    return true;
}

/* Scenario 3: a sustained radial LiDAR trend after settling -> ACQUIRE.
 * The speed is constant and nonzero; that must never mean the object stands.
 */
static bool TestApproachingPerson(void)
{
    CHECK(TriggerRadarVerification(&system_fixture));
    VerificationWindow(&system_fixture, true, 365U, -60);
    CHECK(system_fixture.status.classification == OBJECT_MOVING);
    CHECK(system_fixture.status.state == SYSTEM_ACQUIRE);
    CHECK(!system_fixture.status.target_valid);
    return true;
}

/* Scenario 4: constant range does not disprove transverse motion. A moving
 * radar return cannot establish that the fixed beam's surface is that target.
 */
static bool TestTransverseMotion(void)
{
    CHECK(TriggerRadarVerification(&system_fixture));
    VerificationWindow(&system_fixture, false, 300U, 30);
    CHECK(system_fixture.status.classification == OBJECT_UNKNOWN);
    CHECK(system_fixture.status.state != SYSTEM_TRACK);
    CHECK(!system_fixture.status.target_valid);
    CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background) == 0U);
    return true;
}

/* Scenario 5: polling one old frame is not new evidence, and missing / invalid
 * range must not turn into a zero-distance target or a confirmed map point.
 */
static bool TestDataLoss(void)
{
    SystemFsm_Init(&system_fixture, 0U);
    SystemInputs repeated = Frame(5000U, 225U, 300U, 300U, 30);
    for (uint32_t now = 5000U; now <= 6200U; now += CONTROL_PERIOD_MS) {
        SystemFsm_Update(&system_fixture, &repeated, now);
        CHECK(system_fixture.status.state == SYSTEM_SCAN);
        CHECK(!system_fixture.status.target_valid);
    }
    CHECK(system_fixture.status.sensor_faults != 0U);
    CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background) == 0U);
    SystemInputs invalid = Frame(6220U, system_fixture.status.pan_tenths, 0U, 300U, 0);
    invalid.lidar.valid = false;
    SystemFsm_Update(&system_fixture, &invalid, 6220U);
    CHECK(system_fixture.status.state == SYSTEM_SCAN);
    CHECK(!system_fixture.status.target_valid);
    return true;
}

/* Scenario 6: VERIFY pauses the scan time origin. STATIC resumes at the same
 * angle and in the original direction, then follows the original scan speed.
 */
static bool TestPauseResume(void)
{
    CHECK(TriggerRadarVerification(&system_fixture));
    uint16_t frozen = system_fixture.status.pan_tenths;
    TowerControl_ScanPhase_t direction = system_fixture.scan.phase;
    uint32_t entered = system_fixture.entered_ms;
    CHECK(system_fixture.scan.paused);
    VerificationWindow(&system_fixture, false, 300U, 0);
    CHECK(system_fixture.status.state == SYSTEM_SCAN);
    CHECK(Difference(system_fixture.status.pan_tenths, frozen) <= 1U);
    uint32_t resumed = entered + SERVO_SETTLE_MS + VERIFY_DURATION_MS;
    for (uint32_t delay = 0U; system_fixture.scan.paused &&
         delay <= SERVO_SETTLE_MS + CONTROL_PERIOD_MS; delay += CONTROL_PERIOD_MS) {
        resumed += CONTROL_PERIOD_MS;
        SystemInputs quiet = Frame(resumed, frozen, 300U, 300U, 0);
        SystemFsm_Update(&system_fixture, &quiet, resumed);
        CHECK(Difference(system_fixture.status.pan_tenths, frozen) <= 1U);
    }
    CHECK(!system_fixture.scan.paused);
    CHECK(system_fixture.scan.phase == direction);
    uint16_t previous = system_fixture.status.pan_tenths;
    SystemInputs input = Frame(resumed + CONTROL_PERIOD_MS, frozen, 300U, 300U, 0);
    SystemFsm_Update(&system_fixture, &input, resumed + CONTROL_PERIOD_MS);
    CHECK(system_fixture.status.pan_tenths >= previous);
    CHECK(Difference(system_fixture.status.pan_tenths, previous) <= 6U);
    return true;
}

/* Scenario 7: fixture starts with an independently confirmed target, then
 * removes all data. TRACK -> LOST expands 8/15/30 degrees -> SCAN by timeout.
 */
static bool TestTargetLost(void)
{
    SystemFsm_Init(&system_fixture, 0U);
    for (uint32_t now = 0U; now <= 8000U; now += CONTROL_PERIOD_MS) {
        SystemInputs empty = {0};
        SystemFsm_Update(&system_fixture, &empty, now);
    }
    ScanMotion_Pause(&system_fixture.scan, 8000U);
    for (uint32_t pass = 1U; pass <= TARGET_CONFIRM_PASSES; ++pass) {
        TargetObservation_t observation = {.angle_tenths = 900U, .distance_cm = 300U,
            .received_ms = 5600U + pass * 800U, .pass_id = pass, .valid = true, .evidence = true};
        (void)TargetTracking_Observe(&system_fixture.target, &observation, observation.received_ms);
    }
    CHECK(system_fixture.target.confirmed);
    system_fixture.status.state = SYSTEM_TRACK;
    system_fixture.status.target_valid = true;
    system_fixture.status.target_tenths = 900U;
    system_fixture.saved_scan_angle = 900U;
    system_fixture.frozen_angle = 900U;
    system_fixture.entered_ms = 8000U;
    system_fixture.search.min_angle = 820U;
    system_fixture.search.max_angle = 980U;
    system_fixture.search.forward = true;
    bool saw_lost = false, saw8 = false, saw15 = false, saw30 = false;
    uint32_t finish = 8000U + TRACK_LOST_MS + 3U * LOST_STAGE_MS + 3000U;
    for (uint32_t now = 8020U; now <= finish; now += CONTROL_PERIOD_MS) {
        SystemInputs empty = {0};
        SystemFsm_Update(&system_fixture, &empty, now);
        if (system_fixture.status.state == SYSTEM_LOST) {
            saw_lost = true;
            saw8 |= system_fixture.status.search_range_tenths == 80U;
            saw15 |= system_fixture.status.search_range_tenths == 150U;
            saw30 |= system_fixture.status.search_range_tenths == 300U;
        }
    }
    CHECK(saw_lost && saw8 && saw15 && saw30);
    CHECK(system_fixture.status.state == SYSTEM_SCAN);
    CHECK(!system_fixture.status.target_valid);
    return true;
}

/* Scenario 8: a pot at3m and motion at8m in the same wide radar sector
 * must not yield a localized moving pot or poison the background map.
 */
static bool TestTwoObjects(void)
{
    CHECK(TriggerRadarVerification(&system_fixture));
    VerificationWindow(&system_fixture, false, 800U, 40);
    CHECK(system_fixture.status.classification == OBJECT_UNKNOWN);
    CHECK(system_fixture.status.state != SYSTEM_TRACK);
    CHECK(!system_fixture.status.target_valid);
    CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background) == 0U);
    return true;
}

static bool TestBackgroundInvariants(void)
{
    BackgroundMap_Init(&map_fixture);
    BackgroundPoint point;
    BackgroundMap_Observe(&map_fixture, 900U, 500U, 1U, true);
    for (uint32_t duplicate = 0U; duplicate < 20U; ++duplicate)
        BackgroundMap_Observe(&map_fixture, 900U, 500U, 1U, true);
    CHECK(!BackgroundMap_Get(&map_fixture, 900U, &point));
    CHECK(point.candidate_confidence == 1U);
    BackgroundMap_Observe(&map_fixture, 900U, 500U, 2U, true);
    CHECK(!BackgroundMap_Get(&map_fixture, 900U, &point));
    BackgroundMap_Observe(&map_fixture, 900U, 500U, 3U, true);
    CHECK(BackgroundMap_Get(&map_fixture, 900U, &point));
    CHECK(point.distance_cm == 500U && BackgroundMap_ConfirmedCount(&map_fixture) == 1U);
    /* Missing neighbors explicitly prevent pretending a depth edge is motion. */
    CHECK(!BackgroundMap_IsChange(&map_fixture, 900U, 300U));
    for (uint32_t pass = 4U; pass <= 10U; ++pass)
        BackgroundMap_Observe(&map_fixture, 900U, 300U, pass, true);
    CHECK(BackgroundMap_Get(&map_fixture, 900U, &point));
    CHECK(point.distance_cm == 500U);
    BackgroundMap_Observe(&map_fixture, 1000U, 300U, 1U, false);
    CHECK(!BackgroundMap_Get(&map_fixture, 1000U, &point));
    CHECK(point.candidate_confidence == 0U);
    BackgroundMap_Observe(&map_fixture, 1000U, 0U, 2U, true);
    CHECK(!BackgroundMap_Get(&map_fixture, 1000U, &point));
    for (uint32_t pass = 11U; pass < 11U + BACKGROUND_CONFIRM_PASSES; ++pass)
        BackgroundMap_RecordStatic(&map_fixture, 900U, 300U, pass);
    CHECK(BackgroundMap_Get(&map_fixture, 900U, &point) && point.distance_cm == 300U);
    return true;
}

static bool TestTrackerInvariants(void)
{
    TargetTracker_t target;
    TargetTracking_Reset(&target);
    for (uint32_t pass = 1U; pass <= TARGET_CONFIRM_PASSES; ++pass) {
        TargetObservation_t observation = {.angle_tenths = (uint16_t)(690U + pass * 10U),
            .distance_cm = (uint16_t)(310U - pass * 10U), .received_ms = 200U + pass * 800U,
            .pass_id = pass, .valid = true, .evidence = true};
        bool confirmed = TargetTracking_Observe(&target, &observation, observation.received_ms);
        CHECK(confirmed == (pass == TARGET_CONFIRM_PASSES));
        uint8_t confirmations = target.confirmations;
        CHECK(!TargetTracking_Observe(&target, &observation, observation.received_ms));
        CHECK(target.confirmations == confirmations);
    }
    CHECK(target.confirmed && target.velocity_valid);
    CHECK(TargetTracking_PredictAngle(&target, target.last_received_ms + 500U) == 726U);
    TargetObservation_t unrelated = {.angle_tenths = 1600U, .distance_cm = 900U,
        .received_ms = 3400U, .pass_id = 4U, .valid = true, .evidence = true};
    CHECK(!TargetTracking_Observe(&target, &unrelated, 3400U));
    CHECK(target.angle_tenths == 720U && target.distance_cm == 280U);
    TargetTracking_BeginReacquire(&target);
    CHECK(!target.confirmed && target.reacquiring && target.confirmations == 0U);
    TargetObservation_t unsupported = {.angle_tenths = 730U, .distance_cm = 270U,
        .received_ms = 3400U, .pass_id = 4U, .valid = true, .evidence = false};
    CHECK(!TargetTracking_Observe(&target, &unsupported, 3400U));
    CHECK(target.confirmations == 0U);
    for (uint32_t pass = 4U; pass <= 6U; ++pass) {
        TargetObservation_t observation = {.angle_tenths = (uint16_t)(690U + pass * 10U),
            .distance_cm = (uint16_t)(310U - pass * 10U), .received_ms = 200U + pass * 800U,
            .pass_id = pass, .valid = true, .evidence = true};
        CHECK(TargetTracking_Observe(&target, &observation, observation.received_ms) == (pass == 6U));
    }
    CHECK(target.confirmed && !target.reacquiring);
    uint16_t minimum, maximum;
    TargetTracking_SearchSector(10U, 80U, &minimum, &maximum);
    CHECK(minimum == 0U && maximum == 90U);
    TargetTracking_SearchSector(1790U, 300U, &minimum, &maximum);
    CHECK(minimum == 1490U && maximum == 1800U);
    return true;
}

static bool TestVerificationInvariants(void)
{
    ObjectDetection_t detection;
    ObjectDetection_Begin(&detection, 1000U);
    for (uint32_t duplicate = 0U; duplicate < 100U; ++duplicate) {
        ObjectDetection_AddLidar(&detection, 300U, 1000U, true);
        ObjectDetection_AddRadar(&detection, 300U, 0, 1000U, true, true, true);
    }
    CHECK(detection.lidar_samples == 1U && detection.radar_samples == 1U);
    CHECK(ObjectDetection_Classify(&detection) == OBJECT_UNKNOWN);
    ObjectDetection_Begin(&detection, 1000U);
    for (uint32_t sample = 0U; sample <= 10U; ++sample) {
        ObjectDetection_AddLidar(&detection, 300U, 1000U + sample * 100U, true);
        ObjectDetection_AddRadar(&detection, 300U, 0, 1000U + sample * 100U, true, true, true);
    }
    CHECK(ObjectDetection_Classify(&detection) == OBJECT_STATIC);
    ObjectDetection_AddLidar(&detection, 0U, 2020U, false);
    CHECK(ObjectDetection_Classify(&detection) == OBJECT_UNKNOWN);
    return true;
}

static bool TestWraparound(void)
{
    ScanMotion scan;
    uint32_t start = UINT32_MAX - 1999U;
    ScanMotion_Init(&scan, start);
    ScanMotion_Update(&scan, start + 2000U);
    CHECK(scan.pulse_us == 1000U);
    ScanMotion_Update(&scan, start + 4000U);
    CHECK(scan.pulse_us == PAN_PWM_MIN_US && scan.phase == TOWER_SCAN_FORWARD);
    ScanMotion_Pause(&scan, start + 8000U);
    uint16_t paused = scan.pulse_us;
    ScanMotion_Update(&scan, start + 10000U);
    CHECK(scan.pulse_us == paused);
    ScanMotion_Resume(&scan, start + 10000U);
    ScanMotion_Update(&scan, start + 10000U);
    CHECK(scan.pulse_us == paused);
    ScanMotion_Update(&scan, start + 14000U);
    CHECK(scan.pulse_us == PAN_PWM_MAX_US && scan.phase == TOWER_SCAN_BACKWARD);
    return true;
}

static void AcquisitionFixture(void)
{
    SystemFsm_Init(&system_fixture, 0U);
    for (uint32_t pass = 1U; pass <= BACKGROUND_CONFIRM_PASSES; ++pass) {
        for (uint16_t angle = 0U; angle <= 1800U; angle += 10U)
            BackgroundMap_Observe(&system_fixture.background, angle, 500U, pass, true);
    }
    ScanMotion_Update(&system_fixture.scan, 8000U);
    ScanMotion_Pause(&system_fixture.scan, 8000U);
    system_fixture.status.state = SYSTEM_ACQUIRE;
    system_fixture.status.classification = OBJECT_MOVING;
    system_fixture.status.pan_tenths = 900U;
    system_fixture.saved_scan_angle = 900U;
    system_fixture.frozen_angle = 900U;
    system_fixture.entered_ms = 8000U;
    system_fixture.last_update_ms = 8000U;
    system_fixture.status.search_range_tenths = ACQUIRE_LOCAL_RANGE_TENTHS;
    system_fixture.search.min_angle = 820U;
    system_fixture.search.max_angle = 980U;
    system_fixture.search.forward = true;
    system_fixture.search.pass_id = 1U;
}

/* A changed map cell can also be a newly placed stationary pot. A previous
 * movement elsewhere does not authorize converting every changed depth into
 * a track. Repeated spatial centroids alone cannot prove motion.
 */
static bool TestStationaryForegroundNotTracked(void)
{
    AcquisitionFixture();
    for (uint32_t elapsed = CONTROL_PERIOD_MS; elapsed <= 6000U; elapsed += CONTROL_PERIOD_MS) {
        uint32_t now = 8000U + elapsed;
        SystemInputs input = Frame(now, system_fixture.status.pan_tenths, 300U, 300U, 0);
        SystemFsm_Update(&system_fixture, &input, now);
        CHECK(system_fixture.status.state != SYSTEM_TRACK);
        CHECK(!system_fixture.status.target_valid);
    }
    return true;
}

static bool TestAcquisitionReachesTrack(void)
{
    AcquisitionFixture();
    bool saw_track = false;
    for (uint32_t elapsed = CONTROL_PERIOD_MS; elapsed <= 6000U; elapsed += CONTROL_PERIOD_MS) {
        uint32_t now = 8000U + elapsed;
        uint16_t distance = (uint16_t)(400U - elapsed / 25U);
        SystemInputs input = Frame(now, system_fixture.status.pan_tenths, distance, distance, -40);
        SystemFsm_Update(&system_fixture, &input, now);
        saw_track |= system_fixture.status.state == SYSTEM_TRACK && system_fixture.status.target_valid;
    }
    CHECK(saw_track);
    return true;
}

static bool TestMotionHistory(void)
{
    MotionHistory history = {0};
    uint16_t pan = 123U, tilt = 456U;
    CHECK(!MotionHistory_Get(&history, 1000U, &pan, &tilt));
    CHECK(pan == 123U && tilt == 456U);
    MotionHistory_Record(&history, 1000U, 400U, 450U);
    MotionHistory_Record(&history, 1020U, 410U, 460U);
    CHECK(MotionHistory_Get(&history, 1010U, &pan, &tilt));
    CHECK(pan == 400U && tilt == 450U); /* Do not use a future command. */
    CHECK(MotionHistory_Get(&history, 1020U, &pan, &tilt));
    CHECK(pan == 410U && tilt == 460U);
    CHECK(!MotionHistory_Get(&history, 999U, &pan, &tilt));
    CHECK(!MotionHistory_Get(&history, 1021U + ORIENTATION_MAX_GAP_MS, &pan, &tilt));

    history = (MotionHistory){0};
    MotionHistory_Record(&history, 1000U, 400U, 450U);
    MotionHistory_Record(&history, 1200U, 500U, 450U);
    CHECK(!MotionHistory_Get(&history, 1100U, &pan, &tilt)); /* Interior gap. */
    for (uint32_t point = 0U; point < ORIENTATION_HISTORY_SIZE + 8U; ++point)
        MotionHistory_Record(&history, 2000U + point * 20U, (uint16_t)point, 450U);
    CHECK(history.count == ORIENTATION_HISTORY_SIZE);
    CHECK(!MotionHistory_Get(&history, 1000U, &pan, &tilt)); /* Ring overwritten. */

    history = (MotionHistory){0};
    MotionHistory_Record(&history, UINT32_MAX - 20U, 100U, 450U);
    MotionHistory_Record(&history, 5U, 200U, 450U);
    CHECK(MotionHistory_Get(&history, 0U, &pan, &tilt));
    CHECK(pan == 100U);
    CHECK(MotionHistory_Get(&history, 5U, &pan, &tilt) && pan == 200U);
    CHECK(!MotionHistory_Get(&history, 6U + ORIENTATION_MAX_GAP_MS, &pan, &tilt));
    return true;
}

static void TFMiniFrame(uint8_t frame[9], uint16_t distance, uint16_t strength)
{
    frame[0] = 0x59U; frame[1] = 0x59U;
    frame[2] = (uint8_t)distance; frame[3] = (uint8_t)(distance >> 8);
    frame[4] = (uint8_t)strength; frame[5] = (uint8_t)(strength >> 8);
    frame[6] = 0U; frame[7] = 0U; frame[8] = 0U;
    for (size_t byte = 0U; byte < 8U; ++byte)
        frame[8] = (uint8_t)(frame[8] + frame[byte]);
}

static SensorParseResult_t TFMiniFeedFrame(TFMini_Parser_t *parser,
                                            TFMini_Measurement_t *measurement,
                                            const uint8_t frame[9])
{
    SensorParseResult_t result = SENSOR_PARSE_NONE;
    for (size_t byte = 0U; byte < 9U; ++byte)
        result = TFMini_ParserFeed(parser, frame[byte], measurement);
    return result;
}

static bool TestTFMiniProtocol(void)
{
    TFMini_Parser_t parser = {0};
    TFMini_Measurement_t measurement = {0};
    uint8_t frame[9];
    TFMiniFrame(frame, 300U, 4801U);
    CHECK(TFMiniFeedFrame(&parser, &measurement, frame) == SENSOR_PARSE_FRAME);
    CHECK(measurement.valid && measurement.distance_cm == 300U && measurement.strength == 4801U);
    frame[8] ^= 1U;
    CHECK(TFMiniFeedFrame(&parser, &measurement, frame) == SENSOR_PARSE_ERROR);
    CHECK(measurement.distance_cm == 300U); /* Corruption never publishes new range. */

    /* A truncated prior frame contains the beginning of the next valid frame.
     * Resynchronization must preserve that embedded 59 59 header and recover.
     */
    TFMini_ParserReset(&parser);
    const uint8_t prefix[] = {0x59U, 0x59U, 1U, 2U, 3U};
    for (size_t byte = 0U; byte < sizeof(prefix); ++byte)
        (void)TFMini_ParserFeed(&parser, prefix[byte], &measurement);
    TFMiniFrame(frame, 300U, 4801U);
    uint8_t errors = 0U, frames = 0U;
    for (size_t byte = 0U; byte < sizeof(frame); ++byte) {
        SensorParseResult_t result = TFMini_ParserFeed(&parser, frame[byte], &measurement);
        if (result == SENSOR_PARSE_ERROR) errors++;
        if (result == SENSOR_PARSE_FRAME) frames++;
    }
    CHECK(errors == 1U && frames == 1U && measurement.valid && measurement.distance_cm == 300U);
    TFMiniFrame(frame, TFMINI_MIN_DISTANCE_CM - 1U, 4801U);
    CHECK(TFMiniFeedFrame(&parser, &measurement, frame) == SENSOR_PARSE_FRAME && !measurement.valid);
    TFMiniFrame(frame, TFMINI_MAX_DISTANCE_CM + 1U, 4801U);
    CHECK(TFMiniFeedFrame(&parser, &measurement, frame) == SENSOR_PARSE_FRAME && !measurement.valid);
    TFMiniFrame(frame, 300U, TFMINI_MIN_STRENGTH - 1U);
    CHECK(TFMiniFeedFrame(&parser, &measurement, frame) == SENSOR_PARSE_FRAME && !measurement.valid);
    TFMiniFrame(frame, 300U, UINT16_MAX);
    CHECK(TFMiniFeedFrame(&parser, &measurement, frame) == SENSOR_PARSE_FRAME && !measurement.valid);
    TFMiniFrame(frame, TFMINI_MIN_DISTANCE_CM, TFMINI_MIN_STRENGTH);
    CHECK(TFMiniFeedFrame(&parser, &measurement, frame) == SENSOR_PARSE_FRAME && measurement.valid);
    TFMiniFrame(frame, TFMINI_MAX_DISTANCE_CM, TFMINI_MIN_STRENGTH);
    CHECK(TFMiniFeedFrame(&parser, &measurement, frame) == SENSOR_PARSE_FRAME && measurement.valid);
    return true;
}

static bool TestVerificationStaleTail(void)
{
    ObjectDetection_t detection;
    ObjectDetection_Begin(&detection, 1000U);
    for (uint32_t sample = 0U; sample <= 10U; ++sample) {
        ObjectDetection_AddLidar(&detection, 300U, 1000U + sample * 100U, true);
        ObjectDetection_AddRadar(&detection, 300U, 0, 1000U + sample * 100U, true, true, true);
    }
    CHECK(ObjectDetection_ClassifyAt(&detection, 2000U) == OBJECT_STATIC);
    CHECK(ObjectDetection_Classify(&detection) == OBJECT_STATIC);
    CHECK(ObjectDetection_ClassifyAt(&detection, 2001U + LIDAR_MAX_AGE_MS) == OBJECT_UNKNOWN);
    /* Keep LiDAR current so the next rejection is specifically a stale radar. */
    for (uint32_t now = 2200U; now <= 2600U; now += 200U)
        ObjectDetection_AddLidar(&detection, 300U, now, true);
    CHECK(ObjectDetection_Classify(&detection) == OBJECT_STATIC);
    CHECK(ObjectDetection_ClassifyAt(&detection, 2600U) == OBJECT_UNKNOWN);
    ObjectDetection_Begin(&detection, 1000U);
    for (uint32_t sample = 0U; sample <= 10U; ++sample)
        ObjectDetection_AddRadar(&detection, 300U, 30, 1000U + sample * 100U, true, true, true);
    CHECK(ObjectDetection_ClassifyAt(&detection, 2000U) == OBJECT_MOVING);
    CHECK(ObjectDetection_ClassifyAt(&detection, 2001U + RADAR_MAX_AGE_MS) == OBJECT_UNKNOWN);
    return true;
}

static void LostFixture(void)
{
    AcquisitionFixture();
    for (uint32_t pass = 1U; pass <= TARGET_CONFIRM_PASSES; ++pass) {
        TargetObservation_t observation = {.angle_tenths = 900U, .distance_cm = 300U,
            .received_ms = 5600U + pass * 800U, .pass_id = pass, .valid = true, .evidence = true};
        (void)TargetTracking_Observe(&system_fixture.target, &observation, observation.received_ms);
    }
    TargetTracking_BeginReacquire(&system_fixture.target);
    system_fixture.status.state = SYSTEM_LOST;
    system_fixture.search.pass_id = TARGET_CONFIRM_PASSES + 1U;
}

static bool TestLostReacquisition(void)
{
    LostFixture();
    CHECK(system_fixture.target.reacquiring && !system_fixture.target.confirmed);
    bool recovered = false;
    for (uint32_t elapsed = CONTROL_PERIOD_MS; elapsed <= 4000U; elapsed += CONTROL_PERIOD_MS) {
        uint32_t now = 8000U + elapsed;
        SystemInputs input = Frame(now, system_fixture.status.pan_tenths, 300U, 300U, 0);
        SystemFsm_Update(&system_fixture, &input, now);
        if (system_fixture.status.state == SYSTEM_TRACK) {
            CHECK(system_fixture.status.target_valid && system_fixture.target.confirmations >= TARGET_CONFIRM_PASSES);
            recovered = true;
            break;
        }
    }
    CHECK(recovered);
    return true;
}

static bool TestLostRejectsUnrelatedCluster(void)
{
    LostFixture();
    for (uint32_t elapsed = CONTROL_PERIOD_MS; elapsed <= 4000U; elapsed += CONTROL_PERIOD_MS) {
        uint32_t now = 8000U + elapsed;
        SystemInputs input = Frame(now, system_fixture.status.pan_tenths, 800U, 800U, 30);
        SystemFsm_Update(&system_fixture, &input, now);
        CHECK(system_fixture.status.state != SYSTEM_TRACK);
        CHECK(!system_fixture.status.target_valid);
        CHECK(system_fixture.target.distance_cm == 300U && system_fixture.target.last_received_ms == 8000U);
    }
    return true;
}

int main(void)
{
    static const struct { const char *name; bool (*run)(void); } tests[] = {
        {"1 scan 8s / 8s", TestScan},
        {"2 static pot", TestStaticPot},
        {"3 approaching person", TestApproachingPerson},
        {"4 transverse / ambiguous motion", TestTransverseMotion},
        {"5 stale / invalid data", TestDataLoss},
        {"6 scan pause and resume", TestPauseResume},
        {"7 target lost and fallback", TestTargetLost},
        {"8 radar target plus static pot", TestTwoObjects},
        {"background invariants", TestBackgroundInvariants},
        {"tracker confirmation and identity", TestTrackerInvariants},
        {"verification timestamp deduplication", TestVerificationInvariants},
        {"millisecond wraparound", TestWraparound},
        {"stationary changed foreground is not a track", TestStationaryForegroundNotTracked},
        {"moving foreground can acquire and track", TestAcquisitionReachesTrack},
        {"motion history missing stale and wrap", TestMotionHistory},
        {"TFmini corruption resynchronization and invalid range", TestTFMiniProtocol},
        {"verification stale final samples", TestVerificationStaleTail},
        {"LOST reacquisition needs confirmed consistent passes", TestLostReacquisition},
        {"LOST rejects an unrelated distance cluster", TestLostRejectsUnrelatedCluster},
    };
    for (size_t index = 0U; index < sizeof(tests) / sizeof(tests[0]); ++index) {
        test_cases++;
        if (!tests[index].run()) {
            test_failure_name = tests[index].name;
            test_failures++;
            test_failure_bitmap |= (uint32_t)1U << index;
        }
    }
    return (int)test_failures;
}
