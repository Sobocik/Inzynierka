#include "system_fsm.h"
#include <math.h>
#include <string.h>

_Static_assert(EVENT_OPEN_CONFIRM_SAMPLES >= EVENT_CONFIRM_SAMPLES,
               "Open-space events must not need fewer samples than wall changes");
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
static uint16_t TrackingCenter(const SystemFsm *f, uint32_t now)
{
    /* A short lead compensates delayed steering. The filter still bounds
     * the projection from the last accepted observation to 500 ms. */
    return TargetTracking_PredictAngle(&f->target, now + TARGET_STEERING_LEAD_MS);
}
static void ResumeScan(SystemFsm *f, uint32_t now)
{
    if ((f->status.state == SYSTEM_VERIFY || f->status.state == SYSTEM_ACQUIRE) &&
        (f->status.verify_trigger & VERIFY_SOURCE_LIDAR)) {
        f->suppression_active = true;
        f->suppression_ms = now;
        f->suppressed_angle = f->event_lidar_angle;
        f->suppressed_distance = f->event_lidar_distance;
    }
    Enter(f, SYSTEM_SCAN, now);
    f->resume_pending = true;
    f->arrived = false;
    f->cooldown_ms = now; f->cooldown_active = true;
    f->changed_count = 0U; f->radar_motion_count = 0U;
    f->status.target_valid = false;
    f->status.search_range_tenths = 0U;
}
static bool LidarValid(const SystemInputs *in, uint32_t now)
{
    return in->lidar.has_sample && in->lidar.valid && in->lidar.orientation_valid &&
        in->lidar.angle_tenths <= 1800U &&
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
        (speed < 0 ? -speed : speed) > (int32_t)RADAR_MOTION_MIN_CMS;
}
static uint32_t LidarCommandTime(const SystemLidar *lidar)
{
    return lidar->measurement_ms - SERVO_LAG_MS - CONTROL_PERIOD_MS;
}

static bool FromCurrentScanPass(const ScanMotion *scan, const SystemLidar *lidar, uint32_t now)
{
    uint32_t pass_begin = scan->motion_started_ms;
    if (scan->phase == TOWER_SCAN_BACKWARD) {
        pass_begin += SCAN_HALF_CYCLE_MS;
    }
    /* A delayed sample from before a reversal must not vote in the new pass.
     * Use the same command time as the orientation-history lookup. */
    uint32_t command_ms = LidarCommandTime(lidar);
    return (uint32_t)(now - command_ms) <= (uint32_t)(now - pass_begin);
}
void SystemFsm_RequestBackgroundRemap(SystemFsm *f)
{
    if (f->status.map_phase == MAP_FROZEN) {
        f->remap_requested = true;
    }
}

static void BeginMapping(SystemFsm *f)
{
    BackgroundMap_Init(&f->background);
    f->map_started_ms = f->scan.motion_started_ms;
    f->status.map_phase = MAP_FIRST_SWEEP;
    f->remap_requested = false;
    f->suppression_active = false;
    f->changed_count = 0U;
    f->radar_motion_count = 0U;
    f->status.verify_trigger = 0U;
    f->status.classification = OBJECT_UNKNOWN;
}

static void MapInitialSweeps(SystemFsm *f, const SystemInputs *in, uint32_t now,
                            bool new_lidar, bool lidar_ok, bool moving_radar)
{
    const uint32_t cycle_ms = 2U * SCAN_HALF_CYCLE_MS;
    const SystemLidar *lidar = &in->lidar;
    uint32_t sample_offset = LidarCommandTime(lidar) - f->map_started_ms;
    if (new_lidar && lidar->orientation_valid && lidar->angle_tenths <= 1800U &&
        sample_offset < cycle_ms &&
        (uint32_t)(now - lidar->received_ms) <= LIDAR_MAX_AGE_MS) {
        /* Samples delivered after the reversal still belong to their original
         * pass. Positive radar evidence excludes the sampled bin, not a bearing. */
        uint32_t pass = sample_offset < SCAN_HALF_CYCLE_MS ? 1U : 2U;
        if (moving_radar) {
            BackgroundMap_Exclude(&f->background, lidar->angle_tenths, pass);
        } else if (!lidar_ok) {
            /* Oriented and fresh, but no usable return: record empty space
             * (e.g. nothing within 12 m) instead of discarding the bin. */
            BackgroundMap_ObserveEmpty(&f->background, lidar->angle_tenths, pass);
        } else {
            BackgroundMap_Observe(&f->background, lidar->angle_tenths,
                                  lidar->distance_cm, pass, true);
        }
    }

    uint32_t elapsed = now - f->map_started_ms;
    if (elapsed >= cycle_ms) {
        BackgroundMap_Freeze(&f->background);
        f->status.map_phase = MAP_FROZEN;
    } else if (elapsed >= SCAN_HALF_CYCLE_MS) {
        f->status.map_phase = MAP_SECOND_SWEEP;
    }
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
    uint32_t previous_cycle = f->scan.motion_started_ms;
    ScanMotion_Update(&f->scan, now);
    f->status.scan_phase = f->scan.phase;
    f->status.pan_tenths = PulseAngle(f->scan.pulse_us);
    if (f->scan.phase == TOWER_SCAN_POSITIONING_START) return;
    bool moving_radar = radar_ok && RadarMoving(&in->radar);
    if (f->status.map_phase == MAP_POSITIONING ||
        (f->remap_requested && f->scan.motion_started_ms != previous_cycle &&
         f->scan.phase == TOWER_SCAN_FORWARD)) {
        BeginMapping(f);
    }
    if (f->status.map_phase != MAP_FROZEN) {
        MapInitialSweeps(f, in, now, new_lidar, lidar_ok, moving_radar);
        return;
    }
    if (new_radar) {
        if (moving_radar) {
            if (f->radar_motion_count < EVENT_CONFIRM_SAMPLES) f->radar_motion_count++;
        } else f->radar_motion_count = 0U;
    }
    bool scan_sample = lidar_ok && FromCurrentScanPass(&f->scan, &in->lidar, now);
    bool changed = scan_sample && BackgroundMap_IsChange(&f->background,
        in->lidar.angle_tenths, in->lidar.distance_cm);
    if (f->suppression_active && (uint32_t)(now - f->suppression_ms) >= LIDAR_REPEAT_SUPPRESSION_MS) {
        f->suppression_active = false;
    }
    if (changed && f->suppression_active &&
        AbsDiff(f->suppressed_angle, in->lidar.angle_tenths) <= 2U * ANGLE_UNCERTAINTY_TENTHS &&
        AbsDiff(f->suppressed_distance, in->lidar.distance_cm) <= VERIFY_LIDAR_COHERENCE_CM) {
        changed = false;
    }
    /* A return where the map saw only empty space has no surface to compare
     * against, so one noisy return must not start an event: require a longer
     * run of returns at a consistent distance. */
    bool open_change = changed &&
        BackgroundMap_IsOpen(&f->background, in->lidar.angle_tenths);
    if (new_lidar) {
        if (changed) {
            if (AbsDiff(in->lidar.angle_tenths, f->last_change_angle) >
                EVENT_LIDAR_MAX_ANGLE_STEP_TENTHS ||
                (open_change && f->changed_count != 0U &&
                 AbsDiff(in->lidar.distance_cm, f->last_change_distance) >
                 EVENT_OPEN_COHERENCE_CM)) f->changed_count = 0U;
            f->last_change_angle = in->lidar.angle_tenths;
            f->last_change_distance = in->lidar.distance_cm;
            if (f->changed_count < EVENT_OPEN_CONFIRM_SAMPLES) f->changed_count++;
        } else f->changed_count = 0U;
    }
    if (f->cooldown_active && (uint32_t)(now - f->cooldown_ms) >= EVENT_COOLDOWN_MS) {
        f->cooldown_active = false;
    }
    bool lidar_trigger = changed && f->changed_count >=
        (open_change ? EVENT_OPEN_CONFIRM_SAMPLES : EVENT_CONFIRM_SAMPLES);
    bool radar_trigger = moving_radar && f->radar_motion_count >= EVENT_CONFIRM_SAMPLES;
    if (!f->cooldown_active && (lidar_trigger || radar_trigger)) {
        /* Freeze both scan clock and output; radar is only sector evidence. */
        ScanMotion_Pause(&f->scan, now);
        f->saved_scan_angle = f->status.pan_tenths;
        f->frozen_angle = f->status.pan_tenths;
        f->status.verify_trigger = (uint8_t)((lidar_trigger ? VERIFY_SOURCE_LIDAR : 0U) |
                                            (radar_trigger ? VERIFY_SOURCE_RADAR : 0U));
        f->event_lidar_angle = in->lidar.angle_tenths;
        f->event_lidar_distance = in->lidar.distance_cm;
        f->radar_sector_angle = moving_radar && in->radar.orientation_valid &&
            in->radar.angle_tenths <= 1800U ? in->radar.angle_tenths : f->frozen_angle;
        f->status.classification = OBJECT_UNKNOWN;
        ObjectDetection_Begin(&f->verification, now + SERVO_SETTLE_MS, f->status.verify_trigger);
        Enter(f, SYSTEM_VERIFY, now);
    }
}
static void Verify(SystemFsm *f, const SystemInputs *in, uint32_t now,
                   bool new_lidar, bool new_radar, bool lidar_ok, bool radar_ok)
{
    f->status.pan_tenths = f->frozen_angle;
    if ((uint32_t)(now - f->entered_ms) < SERVO_SETTLE_MS) return;
    bool lidar_settled = lidar_ok &&
        (uint32_t)(now - LidarCommandTime(&in->lidar)) <= (uint32_t)(now - f->entered_ms) &&
        AbsDiff(in->lidar.angle_tenths, f->frozen_angle) <= ANGLE_UNCERTAINTY_TENTHS;
    if (new_lidar && (uint32_t)(now - in->lidar.received_ms) <= LIDAR_MAX_AGE_MS) {
        bool changed = lidar_settled && BackgroundMap_IsChange(&f->background,
            in->lidar.angle_tenths, in->lidar.distance_cm);
        ObjectDetection_AddLidar(&f->verification, in->lidar.measurement_ms,
            in->lidar.distance_cm, lidar_settled, changed);
    }
    if (new_radar && radar_ok) {
        ObjectDetection_AddRadar(&f->verification, in->radar.received_ms - RADAR_TRANSPORT_DELAY_MS,
                                  RadarMoving(&in->radar));
    }
    if ((uint32_t)(now - f->entered_ms) < SERVO_SETTLE_MS + VERIFY_DURATION_MS) return;
    f->status.classification = ObjectDetection_ClassifyAt(&f->verification, now);
    ++f->status.verify_results;
    bool local = f->status.classification == OBJECT_SEARCH_LIDAR;
    if (!local && f->status.classification != OBJECT_SEARCH_RADAR) {
        ResumeScan(f, now);
        return;
    }
    TargetTracking_Reset(&f->target);
    f->candidate_moved = false;
    SearchInit(f, local ? f->event_lidar_angle : f->radar_sector_angle,
              local ? ACQUIRE_LOCAL_RANGE_TENTHS : RADAR_SECTOR_HALF_TENTHS);
    Enter(f, SYSTEM_ACQUIRE, now);
}
/* Returns true when accepting a cluster changed the search sector. */
static bool CompleteCluster(SystemFsm *f, uint32_t now)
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
                AbsDiff(o.distance_cm, f->candidate_origin_distance) >= TARGET_MOVEMENT_DELTA_CM))
            f->candidate_moved = true;
        /* A repeated, stationary change of background is not a moving target. */
        if (confirmed && f->status.state != SYSTEM_TRACK &&
            (f->status.state == SYSTEM_LOST || f->candidate_moved)) {
            Enter(f, SYSTEM_TRACK, now);
            SearchInit(f, TrackingCenter(f, now), TRACK_SEARCH_RANGE_TENTHS);
            return true;
        } else if ((f->status.state == SYSTEM_ACQUIRE || f->status.state == SYSTEM_LOST) && accepted &&
                   f->status.search_range_tenths > ACQUIRE_LOCAL_RANGE_TENTHS) {
            SearchInit(f, f->target.angle_tenths, ACQUIRE_LOCAL_RANGE_TENTHS);
            return true;
        }
        if (accepted && f->status.state == SYSTEM_TRACK) {
            TargetTracking_SearchSector(TrackingCenter(f, now),
                TRACK_SEARCH_RANGE_TENTHS, &f->search.min_angle, &f->search.max_angle);
        }
    }
    f->search.hits = 0U; f->search.angle_sum = 0U; f->search.distance_sum = 0U;
    f->search.time_sum = 0U;
    return false;
}
static void Search(SystemFsm *f, const SystemInputs *in, uint32_t now,
                   uint32_t dt, bool new_lidar, bool lidar_ok)
{
    bool candidate = new_lidar && lidar_ok && in->lidar.distance_cm <= TARGET_TRACK_MAX_CM &&
        in->lidar.angle_tenths >= f->search.min_angle &&
        in->lidar.angle_tenths <= f->search.max_angle &&
        BackgroundMap_IsChange(&f->background, in->lidar.angle_tenths, in->lidar.distance_cm);
    /* No map -> no invented bearing. Only foreground changes supported by
     * the frozen map (a confirmed surface or confirmed empty space) can seed a track. Radar alone cannot supply evidence. */
    if (candidate) {
        if (f->search.hits && (AbsDiff(in->lidar.distance_cm, f->search.candidate_distance) >
            TARGET_ASSOCIATION_DISTANCE_CM || (uint32_t)(in->lidar.received_ms -
            f->search.last_hit_ms) > LIDAR_MAX_AGE_MS) && CompleteCluster(f, now)) return;
        f->search.candidate_distance = in->lidar.distance_cm;
        if (!f->search.hits) f->search.first_hit_ms = in->lidar.received_ms;
        f->search.hits++;
        f->search.time_sum += in->lidar.received_ms - f->search.first_hit_ms;
        f->search.angle_sum += in->lidar.angle_tenths;
        f->search.distance_sum += in->lidar.distance_cm;
        f->search.last_hit_ms = in->lidar.received_ms;
    } else if ((new_lidar && f->search.hits) ||
               (f->search.hits && (uint32_t)(now - f->search.last_hit_ms) > SERVO_SETTLE_MS)) {
        if (CompleteCluster(f, now)) return;
    }
    uint16_t end = f->search.forward ? f->search.max_angle : f->search.min_angle;
    MoveToward(f, end, dt, SEARCH_SPEED_TENTHS_S);
    if (f->status.pan_tenths == end) {
        if (CompleteCluster(f, now)) return;
        f->search.forward = !f->search.forward;
        f->search.pass_id++;
        if (f->status.state == SYSTEM_TRACK) {
            uint16_t center = TrackingCenter(f, now);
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
    if (!lidar_ok || (f->have_lidar && (uint32_t)(now - f->last_lidar_ms) > LIDAR_MAX_AGE_MS))
        f->changed_count = 0U;
    if (!radar_ok || (f->have_radar && (uint32_t)(now - f->last_radar_ms) > RADAR_MAX_AGE_MS))
        f->radar_motion_count = 0U;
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
    f->status.background_ready = BackgroundMap_IsReady(&f->background);
    BackgroundPoint background_here = {0};
    f->status.background_here_valid = BackgroundMap_Get(&f->background,
        f->status.pan_tenths, &background_here);
    f->status.background_here_distance_cm = f->status.background_here_valid ?
        background_here.distance_cm : 0U;
    f->status.background_confidence = background_here.confidence;
    f->status.target_valid = f->status.state == SYSTEM_TRACK && f->target.confirmed;
    f->status.candidate_valid = f->status.state != SYSTEM_SCAN && f->status.state != SYSTEM_VERIFY &&
        f->target.has_sample;
    f->status.candidate_angle_tenths = f->target.angle_tenths;
    f->status.target_tenths = f->target.angle_tenths;
    f->status.target_distance_cm = f->target.distance_cm;
    TargetEstimate_t estimate;
    uint32_t prediction_time = f->status.state == SYSTEM_TRACK ?
        now + TARGET_STEERING_LEAD_MS : now;
    f->status.estimate_valid = f->status.candidate_valid &&
        TargetTracking_GetEstimate(&f->target, prediction_time, &estimate);
    if (f->status.estimate_valid) {
        f->status.estimated_angle_tenths = (int16_t)(estimate.angle_deg * 10.0f + 0.5f);
        f->status.estimated_speed_tenths_s = (int16_t)(estimate.rate_dps * 10.0f);
        f->status.predicted_angle_tenths = (uint16_t)(estimate.predicted_deg * 10.0f + 0.5f);
        f->status.estimate_stddev_tenths = (uint16_t)(sqrtf(estimate.variance_deg2) * 10.0f + 0.5f);
        f->status.prediction_stddev_tenths =
            (uint16_t)(sqrtf(estimate.predicted_variance_deg2) * 10.0f + 0.5f);
    }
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
