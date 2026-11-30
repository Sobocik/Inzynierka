#include "system_fsm.h"
#include <string.h>

static uint16_t AbsDiff(uint16_t a, uint16_t b) { return a > b ? a - b : b - a; }
static uint16_t PulseAngle(uint16_t pulse)
{
    return (uint16_t)(((uint32_t)(pulse - PAN_PWM_MIN_US) * 1800U +
        (PAN_PWM_MAX_US - PAN_PWM_MIN_US) / 2U) / (PAN_PWM_MAX_US - PAN_PWM_MIN_US));
}
static void Enter(SystemFsm *f, SystemState state, uint32_t now)
{
    f->status.state = state; f->entered_ms = now; f->status.transitions++;
}
static void SearchInit(SystemFsm *f, uint16_t center, uint16_t half_range)
{
    uint32_t pass = f->search.pass_id + 1U;
    f->search = (SystemSearch){.forward = true, .pass_id = pass};
    TargetTracking_SearchSector(center, half_range, &f->search.min_angle, &f->search.max_angle);
    f->status.search_range_tenths = half_range;
}
static void ResumeScan(SystemFsm *f, uint32_t now)
{
    Enter(f, SYSTEM_SCAN, now);
    f->resume_pending = true;
    f->arrived = false;
    f->cooldown_ms = now; f->cooldown_active = true;
    f->changed_count = 0U; f->radar_motion_count = 0U;
    f->status.target_valid = false;
}
static bool LidarValid(const SystemInputs *in, uint32_t now)
{
    return in->lidar.has_sample && in->lidar.valid && in->lidar.orientation_valid &&
        (uint32_t)(now - in->lidar.received_ms) <= LIDAR_MAX_AGE_MS;
}
static bool RadarFresh(const SystemInputs *in, uint32_t now)
{
    return in->radar.has_sample && (uint32_t)(now - in->radar.received_ms) <= RADAR_MAX_AGE_MS;
}
static bool RadarMoving(const SystemRadar *r)
{
    int32_t speed = r->speed_cms;
    return r->present && r->speed_valid &&
        (speed < 0 ? -speed : speed) >= (int32_t)RADAR_MOTION_MIN_CMS;
}
static void MoveToward(SystemFsm *f, uint16_t target, uint32_t dt, uint32_t speed)
{
    /* Cap catch-up after a scheduler stall: timing may slip, PWM never jumps. */
    if (dt > CONTROL_PERIOD_MS * 2U) dt = CONTROL_PERIOD_MS * 2U;
    uint32_t budget = speed * dt + f->slew_fraction;
    uint32_t step = budget / 1000U;
    f->slew_fraction = budget % 1000U;
    uint16_t current = f->status.pan_tenths;
    uint16_t delta = AbsDiff(target, current);
    if (step > delta) step = delta;
    f->status.pan_tenths = (uint16_t)(current < target ? current + step : current - step);
}
void SystemFsm_Init(SystemFsm *f, uint32_t now)
{
    memset(f, 0, sizeof(*f));
    f->status.state = SYSTEM_SCAN;
    f->status.classification = OBJECT_UNKNOWN;
    f->status.pan_tenths = PulseAngle(PAN_PWM_CENTER_US);
    f->status.tilt_tenths = TILT_START_DEG_TENTHS;
    f->last_update_ms = now; f->entered_ms = now;
    ScanMotion_Init(&f->scan, now);
    BackgroundMap_Init(&f->background);
    TargetTracking_Reset(&f->target);
}
static void Scan(SystemFsm *f, const SystemInputs *in, uint32_t now,
                 uint32_t dt, bool new_lidar, bool new_radar, bool lidar_ok, bool radar_ok)
{
    if (f->resume_pending) {
        MoveToward(f, f->saved_scan_angle, dt, PAN_MAX_SPEED_TENTHS_S);
        if (f->status.pan_tenths == f->saved_scan_angle && !f->arrived) {
            f->arrived = true; f->arrived_ms = now;
        }
        if (f->arrived && (uint32_t)(now - f->arrived_ms) >= SERVO_SETTLE_MS) {
            ScanMotion_Resume(&f->scan, now);
            f->resume_pending = false;
            /* Allow quiet scanning to recover before another event. */
            f->cooldown_ms = now;
        }
        return;
    }
    ScanMotion_Update(&f->scan, now);
    f->status.scan_phase = f->scan.phase;
    f->status.pan_tenths = PulseAngle(f->scan.pulse_us);
    if (f->scan.phase == TOWER_SCAN_POSITIONING_START) return;
    bool moving_radar = radar_ok && RadarMoving(&in->radar);
    if (new_radar) {
        if (moving_radar) {
            if (f->radar_motion_count < EVENT_CONFIRM_SAMPLES) f->radar_motion_count++;
        } else f->radar_motion_count = 0U;
    }
    bool changed = lidar_ok && BackgroundMap_IsChange(&f->background,
        in->lidar.angle_tenths, in->lidar.distance_cm);
    if (new_lidar) {
        if (changed) {
            if (f->changed_count < EVENT_CONFIRM_SAMPLES) f->changed_count++;
        } else f->changed_count = 0U;
        bool quiet_radar = radar_ok && !moving_radar &&
            (!in->radar.present || in->radar.speed_valid);
        BackgroundMap_Observe(&f->background, in->lidar.angle_tenths,
            in->lidar.distance_cm, f->scan.pass_id, lidar_ok && quiet_radar && !changed);
    }
    bool cooldown = f->cooldown_active && (uint32_t)(now - f->cooldown_ms) < EVENT_COOLDOWN_MS;
    if (!cooldown && ((radar_ok && f->radar_motion_count >= EVENT_CONFIRM_SAMPLES) ||
                     (lidar_ok && f->changed_count >= EVENT_CONFIRM_SAMPLES))) {
        /* Freeze both scan clock and output; radar is only sector evidence. */
        ScanMotion_Pause(&f->scan, now);
        f->saved_scan_angle = f->status.pan_tenths;
        f->frozen_angle = f->status.pan_tenths;
        f->event = *in;
        f->collecting = false; f->retries = 0U;
        f->status.classification = OBJECT_UNKNOWN;
        Enter(f, SYSTEM_VERIFY, now);
    }
}
static void Verify(SystemFsm *f, const SystemInputs *in, uint32_t now,
                   bool new_lidar, bool new_radar, bool lidar_ok, bool radar_ok)
{
    f->status.pan_tenths = f->frozen_angle;
    if (!f->collecting) {
        if ((uint32_t)(now - f->entered_ms) < SERVO_SETTLE_MS) return;
        ObjectDetection_Begin(&f->verification, now);
        f->verify_started_ms = now; f->collecting = true;
    }
    if (new_lidar && lidar_ok)
        ObjectDetection_AddLidar(&f->verification, in->lidar.distance_cm,
            in->lidar.measurement_ms, true);
    if (new_radar && radar_ok)
        ObjectDetection_AddRadar(&f->verification, in->radar.distance_cm,
            in->radar.speed_cms, in->radar.received_ms, in->radar.present,
            in->radar.distance_valid, in->radar.speed_valid);
    if ((uint32_t)(now - f->verify_started_ms) < VERIFY_DURATION_MS) return;
    f->status.classification = ObjectDetection_ClassifyAt(&f->verification, now);
    if (!lidar_ok && f->verification.lidar_has_sample)
        f->status.classification = OBJECT_UNKNOWN;
    if (!radar_ok) f->status.classification = OBJECT_UNKNOWN;
    switch (f->status.classification) {
    case OBJECT_STATIC:
        BackgroundMap_RecordStatic(&f->background, f->frozen_angle,
            ObjectDetection_MeanDistance(&f->verification), f->scan.pass_id);
        ResumeScan(f, now);
        break;
    case OBJECT_MOVING: {
        bool background_candidate = f->event.lidar.valid && f->event.lidar.orientation_valid &&
            BackgroundMap_IsChange(&f->background, f->event.lidar.angle_tenths,
                                    f->event.lidar.distance_cm);
        uint16_t center = background_candidate ? f->event.lidar.angle_tenths : f->frozen_angle;
        TargetTracking_Reset(&f->target);
        f->candidate_moved = false;
        SearchInit(f, center, background_candidate ? ACQUIRE_LOCAL_RANGE_TENTHS : RADAR_SECTOR_HALF_TENTHS);
        Enter(f, SYSTEM_ACQUIRE, now);
        break;
    }
    default:
        if (f->retries++ < VERIFY_RETRIES) {
            ObjectDetection_Begin(&f->verification, now);
            f->verify_started_ms = now;
        } else ResumeScan(f, now);
        break;
    }
}
static void CompleteCluster(SystemFsm *f, uint32_t now)
{
    if (f->search.hits >= SEARCH_MIN_HITS) {
        TargetObservation_t o = {.valid = true, .evidence = true,
            .angle_tenths = (uint16_t)(f->search.angle_sum / f->search.hits),
            .distance_cm = (uint16_t)(f->search.distance_sum / f->search.hits),
            .received_ms = f->search.first_hit_ms + f->search.time_sum / f->search.hits,
            .pass_id = f->search.pass_id};
        bool had_candidate = f->target.has_sample;
        uint32_t previous_ms = f->target.last_received_ms;
        bool confirmed = TargetTracking_Observe(&f->target, &o, now);
        bool accepted = f->target.has_sample && (!had_candidate || previous_ms != f->target.last_received_ms);
        if (accepted && (!had_candidate || f->target.confirmations == 1U)) {
            f->candidate_origin_angle = o.angle_tenths;
            f->candidate_origin_distance = o.distance_cm;
            if (f->status.state == SYSTEM_ACQUIRE) f->candidate_moved = false;
        }
        if (accepted && (AbsDiff(o.angle_tenths, f->candidate_origin_angle) >
                2U * ANGLE_UNCERTAINTY_TENTHS ||
                AbsDiff(o.distance_cm, f->candidate_origin_distance) >= VERIFY_MOTION_DELTA_CM))
            f->candidate_moved = true;
        /* A repeated, stationary change of background is not a moving target. */
        if (confirmed && f->status.state != SYSTEM_TRACK &&
            (f->status.state == SYSTEM_LOST || f->candidate_moved)) {
            Enter(f, SYSTEM_TRACK, now);
            SearchInit(f, f->target.angle_tenths, TRACK_SEARCH_RANGE_TENTHS);
        } else if ((f->status.state == SYSTEM_ACQUIRE || f->status.state == SYSTEM_LOST) && accepted &&
                   f->status.search_range_tenths > ACQUIRE_LOCAL_RANGE_TENTHS) {
            SearchInit(f, f->target.angle_tenths, ACQUIRE_LOCAL_RANGE_TENTHS);
        }
    }
    f->search.hits = 0U; f->search.angle_sum = 0U; f->search.distance_sum = 0U;
    f->search.time_sum = 0U;
}
static void Search(SystemFsm *f, const SystemInputs *in, uint32_t now,
                   uint32_t dt, bool new_lidar, bool lidar_ok)
{
    SystemState previous_state = f->status.state;
    bool candidate = new_lidar && lidar_ok && in->lidar.distance_cm <= TARGET_TRACK_MAX_CM &&
        in->lidar.angle_tenths >= f->search.min_angle &&
        in->lidar.angle_tenths <= f->search.max_angle &&
        BackgroundMap_IsChange(&f->background, in->lidar.angle_tenths, in->lidar.distance_cm);
    /* No map -> no invented bearing. Only foreground changes supported by
     * confirmed background can seed a track. Radar alone cannot supply evidence. */
    if (candidate) {
        if (f->search.hits && AbsDiff(in->lidar.distance_cm, f->search.candidate_distance) >
            TARGET_ASSOCIATION_DISTANCE_CM) CompleteCluster(f, now);
        if (f->status.state != previous_state) return;
        f->search.candidate_distance = in->lidar.distance_cm;
        if (!f->search.hits) f->search.first_hit_ms = in->lidar.received_ms;
        f->search.hits++;
        f->search.time_sum += in->lidar.received_ms - f->search.first_hit_ms;
        f->search.angle_sum += in->lidar.angle_tenths;
        f->search.distance_sum += in->lidar.distance_cm;
        f->search.last_hit_ms = in->lidar.received_ms;
    } else if ((new_lidar && f->search.hits) ||
               (f->search.hits && (uint32_t)(now - f->search.last_hit_ms) > SERVO_SETTLE_MS)) {
        CompleteCluster(f, now);
        if (f->status.state != previous_state) return;
    }
    uint16_t end = f->search.forward ? f->search.max_angle : f->search.min_angle;
    MoveToward(f, end, dt, SEARCH_SPEED_TENTHS_S);
    if (f->status.pan_tenths == end) {
        CompleteCluster(f, now);
        if (f->status.state != previous_state) return;
        f->search.forward = !f->search.forward;
        f->search.pass_id++;
        if (f->status.state == SYSTEM_TRACK) {
            uint16_t center = TargetTracking_PredictAngle(&f->target, now);
            TargetTracking_SearchSector(center, TRACK_SEARCH_RANGE_TENTHS,
                &f->search.min_angle, &f->search.max_angle);
        }
    }
}
void SystemFsm_Update(SystemFsm *f, const SystemInputs *in, uint32_t now)
{
    uint32_t dt = now - f->last_update_ms; f->last_update_ms = now;
    bool lidar_ok = LidarValid(in, now), radar_ok = RadarFresh(in, now);
    bool new_lidar = in->lidar.has_sample && (!f->have_lidar || f->last_lidar_ms != in->lidar.received_ms);
    bool new_radar = in->radar.has_sample && (!f->have_radar || f->last_radar_ms != in->radar.received_ms);
    if (new_lidar) { f->last_lidar_ms = in->lidar.received_ms; f->have_lidar = true; }
    if (new_radar) { f->last_radar_ms = in->radar.received_ms; f->have_radar = true; }
    f->status.sensor_faults = (uint8_t)((!lidar_ok ? 1U : 0U) | (!radar_ok ? 2U : 0U));
    /* Different ranges may be two different objects: diagnostic only, never
     * force the radar bearing onto the LiDAR beam. */
    if (lidar_ok && radar_ok && in->radar.present && in->radar.distance_valid &&
        AbsDiff(in->lidar.distance_cm, in->radar.distance_cm) > RADAR_LIDAR_ASSOCIATION_CM)
        f->status.sensor_faults |= 4U;
    f->status.lidar_angle_tenths = in->lidar.angle_tenths;
    f->status.lidar_orientation_valid = lidar_ok;
    f->status.associated_lidar_ms = in->lidar.measurement_ms;
    switch (f->status.state) {
    case SYSTEM_SCAN: Scan(f, in, now, dt, new_lidar, new_radar, lidar_ok, radar_ok); break;
    case SYSTEM_VERIFY: Verify(f, in, now, new_lidar, new_radar, lidar_ok, radar_ok); break;
    case SYSTEM_ACQUIRE:
        Search(f, in, now, dt, new_lidar, lidar_ok);
        if (f->status.state == SYSTEM_ACQUIRE && (uint32_t)(now - f->entered_ms) >= ACQUIRE_TIMEOUT_MS)
            ResumeScan(f, now);
        break;
    case SYSTEM_TRACK:
        Search(f, in, now, dt, new_lidar, lidar_ok);
        if ((uint32_t)(now - f->target.last_received_ms) >= TRACK_LOST_MS) {
            TargetTracking_BeginReacquire(&f->target);
            f->lost_stage = 0U;
            SearchInit(f, TargetTracking_PredictAngle(&f->target, now), LOST_SEARCH_RANGE_1_TENTHS);
            Enter(f, SYSTEM_LOST, now);
        }
        break;
    case SYSTEM_LOST: {
        uint32_t elapsed = now - f->entered_ms;
        uint8_t stage = (uint8_t)(elapsed / LOST_STAGE_MS);
        if (elapsed >= 3U * LOST_STAGE_MS) { ResumeScan(f, now); break; }
        if (stage != f->lost_stage) {
            f->lost_stage = stage;
            SearchInit(f, TargetTracking_PredictAngle(&f->target, now), stage == 1U ?
                LOST_SEARCH_RANGE_2_TENTHS : LOST_SEARCH_RANGE_3_TENTHS);
        }
        Search(f, in, now, dt, new_lidar, lidar_ok);
        break;
    }
    default: ResumeScan(f, now); break;
    }
    f->status.background_points = BackgroundMap_ConfirmedCount(&f->background);
    BackgroundPoint background_here = {0};
    f->status.background_here_valid = BackgroundMap_Get(&f->background,
        f->status.pan_tenths, &background_here);
    f->status.background_confidence = background_here.confidence;
    f->status.target_valid = f->status.state == SYSTEM_TRACK && f->target.confirmed;
    f->status.target_tenths = f->target.angle_tenths;
    f->status.target_distance_cm = f->target.distance_cm;
}
const char *SystemFsm_StateName(SystemState s)
{
    switch (s) {
    case SYSTEM_SCAN: return "SCAN";
    case SYSTEM_VERIFY: return "VERIFY";
    case SYSTEM_ACQUIRE: return "ACQUIRE";
    case SYSTEM_TRACK: return "TRACK";
    case SYSTEM_LOST: return "LOST";
    default: return "UNKNOWN";
    }
}
const char *SystemFsm_ClassificationName(ObjectClassification c) { return ObjectDetection_Name(c); }
