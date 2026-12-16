/* Portable tests of production C modules; no HAL, UART, RTOS or servo hardware.
 * No stdio / abort is needed by the bare-metal ARM emulator runner.
 * main returns the number of failed cases; exported counters identify failures.
 */
#include "system_fsm.h"
#include "motion_history.h"
#include "sensor_protocol.h"
#include <stddef.h>
uint32_t test_cases, test_failures;
uint64_t test_failure_bitmap;
uint32_t test_failure_line;
const char *test_failure_name;
#define CHECK(condition) do { if (!(condition)) { test_failure_line = __LINE__; return false; } } while (0)

/* Static storage keeps the bare-metal test runner's stack requirements small. */
static SystemFsm system_fixture;
static BackgroundMap_t map_fixture;
static void ConfirmFlatBackground(SystemFsm *fsm, uint16_t distance);

static SystemInputs Frame(uint32_t now, uint16_t angle, uint16_t lidar_cm,
                           uint16_t radar_cm, int16_t radar_speed)
{
    SystemInputs input = {
        .lidar = {.received_ms = now, .measurement_ms = now,
            .distance_cm = lidar_cm, .angle_tenths = angle,
            .tilt_tenths = TILT_START_DEG_TENTHS, .has_sample = true, .valid = true, .orientation_valid = true},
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
    for (uint32_t now = 0U; now < 21000U; now += CONTROL_PERIOD_MS) {
        SystemInputs empty = {0};
        SystemFsm_Update(fsm, &empty, now);
    }
    for (uint32_t frame = 0U; frame < RADAR_MOTION_CONFIRM_SAMPLES; ++frame) {
        uint32_t now = 21000U + frame * CONTROL_PERIOD_MS;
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
    CHECK(system_fixture.status.classification == OBJECT_NO_CONFIRM);
    CHECK(system_fixture.status.state == SYSTEM_SCAN);
    CHECK(!system_fixture.status.target_valid);
    CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background[0]) == 0U);
    return true;
}

/* Scenario 3: a sustained radial LiDAR trend after settling -> ACQUIRE.
 * The speed is constant and nonzero; that must never mean the object stands.
 */
static bool TestApproachingPerson(void)
{
    CHECK(TriggerRadarVerification(&system_fixture));
    VerificationWindow(&system_fixture, true, 365U, -60);
    CHECK(system_fixture.status.classification == OBJECT_SEARCH_RADAR);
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
    CHECK(system_fixture.status.classification == OBJECT_SEARCH_RADAR);
    CHECK(system_fixture.status.state == SYSTEM_ACQUIRE);
    CHECK(!system_fixture.status.target_valid);
    CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background[0]) == 0U);
    return true;
}

/* Scenario 5: polling one old frame is not new evidence, and missing / invalid
 * range must not turn into a zero-distance target or a confirmed map point.
 */
static bool TestDataLoss(void)
{
    SystemFsm_Init(&system_fixture, 0U);
    SystemInputs repeated = Frame(21000U, 225U, 300U, 300U, 30);
    for (uint32_t now = 21000U; now <= 22200U; now += CONTROL_PERIOD_MS) {
        SystemFsm_Update(&system_fixture, &repeated, now);
        CHECK(system_fixture.status.state == SYSTEM_SCAN);
        CHECK(!system_fixture.status.target_valid);
    }
    CHECK(system_fixture.status.sensor_faults != 0U);
    CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background[0]) == 0U);
    SystemInputs invalid = Frame(22220U, system_fixture.status.pan_tenths, 0U, 300U, 0);
    invalid.lidar.valid = false;
    SystemFsm_Update(&system_fixture, &invalid, 22220U);
    CHECK(system_fixture.status.state == SYSTEM_SCAN);
    CHECK(!system_fixture.status.target_valid);
    return true;
}

/* Scenario 6: VERIFY pauses the scan time origin. An unconfirmed event resumes at the same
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
    CHECK(system_fixture.status.classification == OBJECT_SEARCH_RADAR);
    CHECK(system_fixture.status.state == SYSTEM_ACQUIRE);
    CHECK(!system_fixture.status.target_valid);
    CHECK(BackgroundMap_ConfirmedCount(&system_fixture.background[0]) == 0U);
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
    uint16_t prediction = TargetTracking_PredictAngle(&target, target.last_received_ms + 500U);
    CHECK(prediction > 720U && prediction < 732U);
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
    ObjectDetection_Begin(&detection, 1000U, VERIFY_SOURCE_LIDAR | VERIFY_SOURCE_RADAR);
    ObjectDetection_AddLidar(&detection, 999U, 300U, true, true);
    for (uint32_t duplicate = 0U; duplicate < 100U; ++duplicate) {
        ObjectDetection_AddLidar(&detection, 1200U, 300U, true, true);
        ObjectDetection_AddRadar(&detection, 1200U, true);
    }
    CHECK(detection.lidar_hits == 1U && detection.radar_hits == 1U);
    CHECK(ObjectDetection_ClassifyAt(&detection, 1500U) == OBJECT_NO_CONFIRM);
    ObjectDetection_AddLidar(&detection, 1190U, 300U, true, true);
    ObjectDetection_AddLidar(&detection, 1501U, 300U, true, true);
    CHECK(detection.lidar_hits == 1U);
    ObjectDetection_AddLidar(&detection, 1300U, 350U, true, true);
    CHECK(detection.lidar_hits == 1U);
    ObjectDetection_AddLidar(&detection, 1400U, 354U, true, true);
    CHECK(ObjectDetection_ClassifyAt(&detection, 1500U) == OBJECT_SEARCH_LIDAR);
    ObjectDetection_AddRadar(&detection, 1300U, true);
    ObjectDetection_AddRadar(&detection, 1400U, true);
    CHECK(ObjectDetection_ClassifyAt(&detection, 1500U) == OBJECT_SEARCH_RADAR);
    ObjectDetection_AddRadar(&detection, 1490U, false);
    ObjectDetection_AddLidar(&detection, 1490U, 0U, false, false);
    CHECK(ObjectDetection_ClassifyAt(&detection, 1500U) == OBJECT_NO_CONFIRM);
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
    ConfirmFlatBackground(&system_fixture, 500U);
    ScanMotion_Update(&system_fixture.scan, 8000U);
    ScanMotion_Pause(&system_fixture.scan, 8000U);
    system_fixture.status.state = SYSTEM_ACQUIRE;
    system_fixture.status.classification = OBJECT_SEARCH_RADAR;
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
    ObjectDetection_Begin(&detection, 1000U, VERIFY_SOURCE_LIDAR);
    ObjectDetection_AddLidar(&detection, 1010U, 300U, true, true);
    ObjectDetection_AddLidar(&detection, 1030U, 302U, true, true);
    CHECK(ObjectDetection_ClassifyAt(&detection, 1500U) == OBJECT_UNKNOWN);
    ObjectDetection_AddLidar(&detection, 1450U, 302U, true, true);
    CHECK(ObjectDetection_ClassifyAt(&detection, 1500U) == OBJECT_NO_CONFIRM);
    ObjectDetection_AddLidar(&detection, 1470U, 303U, true, true);
    CHECK(ObjectDetection_ClassifyAt(&detection, 1500U) == OBJECT_SEARCH_LIDAR);
    ObjectDetection_AddLidar(&detection, 1490U, 0U, false, false);
    CHECK(ObjectDetection_ClassifyAt(&detection, 1500U) == OBJECT_UNKNOWN);
    ObjectDetection_Begin(&detection, 1000U, VERIFY_SOURCE_RADAR);
    for (uint32_t now = 1050U; now <= 1450U; now += 100U)
        ObjectDetection_AddRadar(&detection, now, true);
    CHECK(ObjectDetection_ClassifyAt(&detection, 1500U) == OBJECT_SEARCH_RADAR);
    CHECK(ObjectDetection_ClassifyAt(&detection, 1451U + RADAR_MAX_AGE_MS) == OBJECT_UNKNOWN);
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

static void ConfirmFlatBackground(SystemFsm *fsm, uint16_t distance)
{
    BackgroundMap_Init(&fsm->background[0]);
    for (uint32_t pass = 1U; pass <= BACKGROUND_CONFIRM_PASSES; ++pass)
        for (uint16_t angle = 0U; angle <= 1800U; angle += 10U)
            BackgroundMap_Observe(&fsm->background[0], angle, distance, pass, true);
    BackgroundMap_Freeze(&fsm->background[0]);
    fsm->status.map_phase = MAP_FROZEN;
}

/* Model the existing integration boundary: an input frame gets its orientation
 * from the command history at estimated exposure time minus mechanical lag.
 * No test writes the commanded PAN to make a spatial target appear in view.
 */
static SystemInputs AssociatedFrame(const MotionHistory *history, uint32_t now,
                                    uint16_t distance, int16_t radar_speed)
{
    SystemInputs input = Frame(now, 0U, distance, distance, radar_speed);
    uint16_t tilt;
    input.lidar.measurement_ms = now - LIDAR_TRANSPORT_DELAY_MS;
    input.lidar.orientation_valid = MotionHistory_Get(history,
        input.lidar.measurement_ms - SERVO_LAG_MS - CONTROL_PERIOD_MS,
        &input.lidar.angle_tenths, &input.lidar.tilt_tenths);
    input.radar.orientation_valid = MotionHistory_Get(history,
        now - RADAR_TRANSPORT_DELAY_MS - SERVO_LAG_MS - CONTROL_PERIOD_MS,
        &input.radar.angle_tenths, &tilt);
    return input;
}

static bool TestInvalidOrientationExcluded(void)
{
    SystemFsm_Init(&system_fixture, 0U);
    for (uint32_t now = 4000U; now <= 4400U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = Frame(now, 900U, 300U, 300U, 0);
        input.lidar.orientation_valid = false;
        SystemFsm_Update(&system_fixture, &input, now);
    }
    BackgroundPoint point;
    CHECK(!BackgroundMap_Get(&system_fixture.background[0], 900U, &point));
    CHECK(point.confidence == 0U);
    ConfirmFlatBackground(&system_fixture, 600U);
    for (uint32_t now = 4420U; now <= 4800U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = Frame(now, 900U, 300U, 300U, 0);
        input.lidar.orientation_valid = false;
        SystemFsm_Update(&system_fixture, &input, now);
        CHECK(system_fixture.status.state == SYSTEM_SCAN);
        CHECK(!system_fixture.status.lidar_orientation_valid);
    }
    AcquisitionFixture();
    for (uint32_t now = 8020U; now <= 11000U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = Frame(now, system_fixture.status.pan_tenths, 300U, 300U, 30);
        input.lidar.orientation_valid = false;
        SystemFsm_Update(&system_fixture, &input, now);
        CHECK(system_fixture.status.state != SYSTEM_TRACK && !system_fixture.target.has_sample);
        CHECK(system_fixture.search.hits == 0U);
    }
    return true;
}

static bool TriggerLidarVerification(void)
{
    SystemFsm_Init(&system_fixture, 0U);
    ConfirmFlatBackground(&system_fixture, 600U);
    for (uint32_t now = 0U; now <= 8000U; now += CONTROL_PERIOD_MS) {
        SystemInputs empty = {0};
        SystemFsm_Update(&system_fixture, &empty, now);
    }
    for (uint32_t frame = 1U; frame <= EVENT_CONFIRM_SAMPLES; ++frame) {
        uint32_t now = 8000U + frame * CONTROL_PERIOD_MS;
        SystemInputs input = Frame(now, 900U, 300U, 0U, 0);
        input.radar.has_sample = false;
        SystemFsm_Update(&system_fixture, &input, now);
    }
    return system_fixture.status.state == SYSTEM_VERIFY &&
        system_fixture.status.verify_trigger == VERIFY_SOURCE_LIDAR;
}

static bool TestLidarChangeTriggersVerification(void)
{
    CHECK(TriggerLidarVerification());
    CHECK(system_fixture.scan.paused && system_fixture.event_lidar_angle == 900U);
    VerificationWindow(&system_fixture, false, 300U, 0);
    CHECK(system_fixture.status.classification == OBJECT_SEARCH_LIDAR);
    CHECK(system_fixture.status.state == SYSTEM_ACQUIRE && !system_fixture.status.target_valid);
    CHECK(system_fixture.search.min_angle == 820U && system_fixture.search.max_angle == 980U);
    BackgroundPoint point;
    CHECK(BackgroundMap_Get(&system_fixture.background[0], 900U, &point));
    CHECK(point.distance_cm == 600U);
    return true;
}

static bool RadarSectorScenario(bool lidar_observes_known_wall)
{
    MotionHistory history = {0};
    SystemFsm_Init(&system_fixture, 0U);
    ConfirmFlatBackground(&system_fixture, 600U);
    uint32_t detected = 0U;
    for (uint32_t now = 0U; now <= 6200U; now += CONTROL_PERIOD_MS) {
        SystemInputs input = AssociatedFrame(&history, now, 600U, 30);
        input.radar.distance_cm = 300U;
        input.radar.has_sample = now >= 5700U;
        input.radar.received_ms = now - now % 100U;
        uint16_t tilt;
        input.radar.orientation_valid = MotionHistory_Get(&history,
            input.radar.received_ms - RADAR_TRANSPORT_DELAY_MS - SERVO_LAG_MS - CONTROL_PERIOD_MS,
            &input.radar.angle_tenths, &tilt);
        if (!lidar_observes_known_wall) input.lidar.has_sample = false;
        SystemFsm_Update(&system_fixture, &input, now);
        MotionHistory_Record(&history, now, system_fixture.status.pan_tenths,
                              system_fixture.status.tilt_tenths);
        if (system_fixture.status.state == SYSTEM_VERIFY) { detected = now; break; }
    }
    CHECK(detected != 0U && system_fixture.scan.paused);
    uint16_t frozen = system_fixture.status.pan_tenths;
    uint16_t radar_angle = system_fixture.radar_sector_angle;
    CHECK(Difference(radar_angle, 400U) <= 5U); /* Coarse view near40 degrees. */
    CHECK(!system_fixture.target.has_sample);
    for (uint32_t elapsed = CONTROL_PERIOD_MS;
         elapsed <= SERVO_SETTLE_MS + VERIFY_DURATION_MS; elapsed += CONTROL_PERIOD_MS) {
        uint32_t now = detected + elapsed;
        SystemInputs input = AssociatedFrame(&history, now, 600U, 30);
        input.radar.distance_cm = 300U;
        input.radar.received_ms = detected + elapsed - elapsed % 100U;
        if (!lidar_observes_known_wall) input.lidar.has_sample = false;
        SystemFsm_Update(&system_fixture, &input, now);
        MotionHistory_Record(&history, now, system_fixture.status.pan_tenths,
                              system_fixture.status.tilt_tenths);
        CHECK(system_fixture.status.pan_tenths == frozen);
        if (elapsed < SERVO_SETTLE_MS) CHECK(system_fixture.verification.radar_hits == 0U);
        if (elapsed < SERVO_SETTLE_MS + VERIFY_DURATION_MS)
            CHECK(system_fixture.status.state == SYSTEM_VERIFY);
    }
    CHECK(system_fixture.status.state == SYSTEM_ACQUIRE);
    CHECK(system_fixture.status.classification == OBJECT_SEARCH_RADAR);
    CHECK(system_fixture.status.verify_trigger == VERIFY_SOURCE_RADAR && !system_fixture.target.has_sample);
    CHECK(system_fixture.search.min_angle == 0U);
    CHECK(system_fixture.search.max_angle == radar_angle + RADAR_SECTOR_HALF_TENTHS);
    CHECK(Difference(system_fixture.search.max_angle, 900U) <= 5U);

    /* A target at80 degrees is generated only when that direction is actually
     * reached in command history. The search must discover it, not assume its
     * bearing from the radar. The first cluster remains an unconfirmed candidate.
     */
    uint32_t search_start = detected + SERVO_SETTLE_MS + VERIFY_DURATION_MS;
    bool found = false;
    for (uint32_t elapsed = CONTROL_PERIOD_MS; elapsed <= 4000U; elapsed += CONTROL_PERIOD_MS) {
        uint32_t now = search_start + elapsed;
        SystemInputs input = AssociatedFrame(&history, now, 600U, 30);
        input.radar.distance_cm = 300U;
        if (input.lidar.orientation_valid && input.lidar.angle_tenths >= 780U &&
            input.lidar.angle_tenths <= 820U) input.lidar.distance_cm = 300U;
        uint16_t previous = system_fixture.status.pan_tenths;
        SystemFsm_Update(&system_fixture, &input, now);
        MotionHistory_Record(&history, now, system_fixture.status.pan_tenths,
                              system_fixture.status.tilt_tenths);
        CHECK(Difference(system_fixture.status.pan_tenths, previous) <=
              PAN_MAX_SPEED_TENTHS_S * CONTROL_PERIOD_MS / 1000U);
        if (system_fixture.target.has_sample) {
            CHECK(Difference(system_fixture.target.angle_tenths, 800U) <= 20U);
            CHECK(system_fixture.target.confirmations == 1U && !system_fixture.status.target_valid);
            found = true; break;
        }
    }
    CHECK(found);
    return true;
}

static bool TestRadarSectorAndActualLidarSearch(void)
{
    CHECK(RadarSectorScenario(false));
    CHECK(RadarSectorScenario(true));
    return true;
}

static bool TestLidarRepeatSuppression(void)
{
    CHECK(TriggerLidarVerification());
    const uint32_t detected = system_fixture.entered_ms;
    const uint16_t angle = system_fixture.event_lidar_angle;
    for (uint32_t elapsed = SERVO_SETTLE_MS; elapsed <= SERVO_SETTLE_MS + VERIFY_DURATION_MS;
         elapsed += CONTROL_PERIOD_MS) {
        SystemInputs input = Frame(detected + elapsed, system_fixture.frozen_angle, 600U, 0U, 0);
        input.radar.has_sample = false;
        SystemFsm_Update(&system_fixture, &input, detected + elapsed);
    }
    CHECK(system_fixture.status.state == SYSTEM_SCAN);
    CHECK(system_fixture.status.classification == OBJECT_NO_CONFIRM);
    CHECK(system_fixture.suppression_active);
    const uint32_t long_enough = SERVO_SETTLE_MS + EVENT_COOLDOWN_MS + 2U * CONTROL_PERIOD_MS;
    for (uint32_t elapsed = CONTROL_PERIOD_MS; elapsed <= long_enough; elapsed += CONTROL_PERIOD_MS) {
        uint32_t now = system_fixture.suppression_ms + elapsed;
        SystemInputs input = Frame(now, angle, 300U, 0U, 0);
        input.radar.has_sample = false;
        SystemFsm_Update(&system_fixture, &input, now);
        CHECK(system_fixture.status.state == SYSTEM_SCAN);
    }
    CHECK(!system_fixture.cooldown_active && system_fixture.suppression_active);
    return true;
}

static SensorParseResult_t C4001FeedLine(C4001_Parser_t *parser,
                                        C4001_Measurement_t *measurement, const char *line)
{
    SensorParseResult_t result = SENSOR_PARSE_NONE;
    for (size_t byte = 0U; line[byte] != '\0'; ++byte)
        result = C4001_ParserFeed(parser, (uint8_t)line[byte], measurement);
    return result;
}

static bool TestC4001Protocol(void)
{
    C4001_Parser_t parser = {0};
    C4001_Measurement_t measurement = {0};
    CHECK(C4001FeedLine(&parser, &measurement,
        "$DFDMD,1,1,3.015,-0.085,123,0,0*\r\n") == SENSOR_PARSE_FRAME);
    CHECK(measurement.mode == C4001_MODE_DISTANCE_SPEED && measurement.target_detected == 1U);
    CHECK(measurement.distance_valid && measurement.distance_cm == 302U);
    CHECK(measurement.speed_valid && measurement.speed_cms == -9 && measurement.energy == 123U);
    CHECK(C4001FeedLine(&parser, &measurement,
        "$DFDMD,1,1,4.00,0.18,321,0,0*\n") == SENSOR_PARSE_FRAME);
    CHECK(measurement.distance_cm == 400U && measurement.speed_cms == 18);
    CHECK(C4001FeedLine(&parser, &measurement, "$DFHPD,1,0,0,0*\r\n") == SENSOR_PARSE_FRAME);
    CHECK(measurement.mode == C4001_MODE_PRESENCE && measurement.target_detected == 1U);
    CHECK(!measurement.distance_valid && !measurement.speed_valid);
    CHECK(measurement.distance_cm == 0U && measurement.speed_cms == 0);
    CHECK(C4001FeedLine(&parser, &measurement,
        "$DFDMD,0,0,0,0,0,0,0*\n") == SENSOR_PARSE_FRAME);
    CHECK(measurement.target_detected == 0U && !measurement.distance_valid && !measurement.speed_valid);
    CHECK(C4001FeedLine(&parser, &measurement,
        "$DFDMD,1,1,3.00,0.10,123,0,0\r\n") == SENSOR_PARSE_ERROR);
    CHECK(C4001FeedLine(&parser, &measurement,
        "$DFDMD,1,1,26.00,0.10,123,0,0*\n") == SENSOR_PARSE_ERROR);
    CHECK(C4001FeedLine(&parser, &measurement,
        "$DFDMD,1,1,3.00,nan,123,0,0*\n") == SENSOR_PARSE_ERROR);
    (void)C4001FeedLine(&parser, &measurement, "$DFDMD,1,interrupted");
    CHECK(C4001FeedLine(&parser, &measurement,
        "$DFDMD,1,1,3.00,-0.25,123,0,0*\n") == SENSOR_PARSE_FRAME);
    CHECK(measurement.distance_cm == 300U && measurement.speed_cms == -25);
    C4001_ParserReset(&parser);
    (void)C4001_ParserFeed(&parser, '$', &measurement);
    uint8_t errors = 0U;
    for (size_t byte = 0U; byte < C4001_LINE_CAPACITY; ++byte)
        if (C4001_ParserFeed(&parser, 'x', &measurement) == SENSOR_PARSE_ERROR) errors++;
    CHECK(errors == 1U);
    CHECK(C4001FeedLine(&parser, &measurement, "$DFHPD,0,0,0,0*\n") == SENSOR_PARSE_FRAME);
    CHECK(measurement.target_detected == 0U && !measurement.distance_valid && !measurement.speed_valid);
    return true;
}

#include "background_cases.h"
#include "kalman_cases.h"

int main(void)
{
    static const struct { const char *name; bool (*run)(void); } tests[] = {
        {"1 scan 8s / 8s", TestScan},
        {"2 static pot", TestStaticPot},
        {"3 sustained radial motion starts acquire", TestApproachingPerson},
        {"4 radar motion alone does not confirm a bearing", TestTransverseMotion},
        {"5 stale / invalid data", TestDataLoss},
        {"6 scan pause and resume", TestPauseResume},
        {"7 target lost and fallback", TestTargetLost},
        {"8 radar target plus static pot", TestTwoObjects},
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
        {"invalid orientation excluded from mapping and detection", TestInvalidOrientationExcluded},
        {"confirmed LiDAR change triggers verification", TestLidarChangeTriggersVerification},
        {"radar40 sector search discovers LiDAR80 candidate", TestRadarSectorAndActualLidarSearch},
        {"LiDAR-only reliable movement with radar absent", TestLidarRepeatSuppression},
        {"C4001 presence signed speed and corrupt lines", TestC4001Protocol},
        {"TestTwoPassMappingModule", TestTwoPassMappingModule},
        {"TestTwoPassMappingRejectsBadEvidence", TestTwoPassMappingRejectsBadEvidence},
        {"TestFrozenBackgroundAndRemapReset", TestFrozenBackgroundAndRemapReset},
        {"TestMappingFsmTwoSweeps", TestMappingFsmTwoSweeps},
        {"TestMappingFsmContamination", TestMappingFsmContamination},
        {"TestMappingDelayedReversal", TestMappingDelayedReversal},
        {"TestMappingManualRemap", TestMappingManualRemap},
        {"TestOpenSpaceMapping", TestOpenSpaceMapping},
        {"TestMappingFsmOpenSpace", TestMappingFsmOpenSpace},
        {"TestOpenSpaceDetection", TestOpenSpaceDetection},
        {"TestOpenSpaceRejectsNoise", TestOpenSpaceRejectsNoise},
        {"TestKalmanInitialization", TestKalmanInitialization},
        {"TestKalmanConstantVelocity", TestKalmanConstantVelocity},
        {"TestKalmanCorrection", TestKalmanCorrection},
        {"TestKalmanNoiseReduction", TestKalmanNoiseReduction},
        {"TestKalmanOutlierTransaction", TestKalmanOutlierTransaction},
        {"TestKalmanDuplicateObservations", TestKalmanDuplicateObservations},
        {"TestKalmanMissingObservation", TestKalmanMissingObservation},
        {"TestKalmanBoundedHorizon", TestKalmanBoundedHorizon},
        {"TestKalmanReacquisition", TestKalmanReacquisition},
        {"TestKalmanEndpoints", TestKalmanEndpoints},
        {"TestKalmanLongRunCovariance", TestKalmanLongRunCovariance},
    };
    _Static_assert(sizeof(tests) / sizeof(tests[0]) <= 64U, "Test failure bitmap is too small");
    for (size_t index = 0U; index < sizeof(tests) / sizeof(tests[0]); ++index) {
        test_cases++;
        if (!tests[index].run()) {
            test_failure_name = tests[index].name;
            test_failures++;
            test_failure_bitmap |= UINT64_C(1) << index;
        }
    }
    return (int)test_failures;
}
