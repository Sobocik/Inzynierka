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
static uint16_t LimitAngle(int32_t angle)
{
    if (angle < 0) return 0U;
    return angle > 1800 ? 1800U : (uint16_t)angle;
}
static bool TimeReached(uint32_t time, uint32_t reference)
{
    return (int32_t)(time - reference) >= 0;
}
static uint32_t ServoTravelMs(uint16_t from, uint16_t to)
{
    uint32_t distance = AbsDiff(from, to);
    return (distance * 1000U + PAN_MAX_SPEED_TENTHS_S - 1U) /
           PAN_MAX_SPEED_TENTHS_S;
}
_Static_assert(TILT_ROW_COUNT >= 1U && TILT_ROW_COUNT <= 32U,
               "TILT_ROW_COUNT must be 1..32 (rows_mapped bit mask)");
_Static_assert(TILT_PATROL_ROW < TILT_ROW_COUNT, "Patrol row outside the matrix");
_Static_assert(TILT_ROW_FIRST_TENTHS + (TILT_ROW_COUNT - 1U) * TILT_ROW_STEP_TENTHS <= 900U,
               "TILT rows outside the nominal TILT range");

static uint16_t LevelTilt(uint8_t level)
{
    return (uint16_t)(TILT_ROW_FIRST_TENTHS + level * TILT_ROW_STEP_TENTHS);
}
/* Working map of the TILT row in use. */
static BackgroundMap_t *Map(SystemFsm *f) { return &f->background; }
static bool RowMapped(const SystemFsm *f, uint8_t level)
{
    return (f->rows_mapped >> level) & 1U;
}
/* Selects the TILT row in use and loads its map row into the working map. */
static void SetLevel(SystemFsm *f, uint8_t level)
{
    if (level == f->level) return;
    f->level = level;
    if (RowMapped(f, level)) BackgroundMap_Unpack(&f->background, f->rows[level]);
    else BackgroundMap_Init(&f->background);
}
/* k-th other row around origin (k = 1..), nearest first:
 * origin+1, origin-1, origin+2, origin-2, ... up to max_distance rows. */
static bool ProbeLevel(uint8_t origin, uint8_t k, uint8_t max_distance, uint8_t *level)
{
    uint8_t found = 0U;
    for (int32_t distance = 1; distance <= (int32_t)max_distance; ++distance) {
        for (int32_t sign = 1; sign >= -1; sign -= 2) {
            int32_t candidate = (int32_t)origin + sign * distance;
            if (candidate < 0 || candidate >= (int32_t)TILT_ROW_COUNT) continue;
            if (++found == k) { *level = (uint8_t)candidate; return true; }
        }
    }
    return false;
}
static void MoveTiltToward(SystemFsm *f, uint16_t target, uint32_t dt)
{
    if (dt > CONTROL_PERIOD_MS * 2U) dt = CONTROL_PERIOD_MS * 2U;
    uint32_t budget = TILT_MAX_SPEED_TENTHS_S * dt + f->tilt_slew_fraction;
    uint32_t step = budget / 1000U;
    f->tilt_slew_fraction = budget % 1000U;
    uint16_t current = f->status.tilt_tenths;
    uint16_t delta = AbsDiff(target, current);
    if (step > delta) step = delta;
    f->status.tilt_tenths = (uint16_t)(current < target ? current + step : current - step);
}
/* Moves TILT toward goal; true once it has been there for SERVO_SETTLE_MS.
 * If TILT already stands at the goal this is immediately true. */
static bool TiltReach(SystemFsm *f, uint16_t goal, uint32_t now, uint32_t dt)
{
    if (goal != f->tilt_goal_tenths) {
        f->tilt_goal_tenths = goal;
        f->tilt_slew_fraction = 0U;
        f->tilt_arrived = f->status.tilt_tenths == goal;
        f->tilt_arrived_ms = now - SERVO_SETTLE_MS;
    }
    if (f->status.tilt_tenths != goal) {
        MoveTiltToward(f, goal, dt);
        if (f->status.tilt_tenths != goal) return false;
    }
    if (!f->tilt_arrived) { f->tilt_arrived = true; f->tilt_arrived_ms = now; }
    return (uint32_t)(now - f->tilt_arrived_ms) >= SERVO_SETTLE_MS;
}
static void SearchInit(SystemFsm *f, uint16_t center, uint16_t half_range)
{
    uint32_t pass = f->search.pass_id + 1U;
    f->search = (SystemSearch){.forward = true, .pass_id = pass};
    TargetTracking_SearchSector(center, half_range, &f->search.min_angle, &f->search.max_angle);
    f->status.search_range_tenths = half_range;
}
static void BeginLocalization(SystemFsm *f, uint32_t now, uint16_t origin,
                              int8_t direction)
{
    f->localize_origin_tenths = LimitAngle(origin);
    f->localize_direction = direction < 0 ? -1 : 1;
    f->localize_symmetric = false;
    f->localize_opposite_phase = false;
    f->localize_alternating = false;
    f->localize_alternate_phase = false;
    f->localize_had_target = f->target.has_sample;
    f->localize_hits = 0U;
    f->localize_sweeps = 0U;
    f->localize_candidate_angle_tenths = 0U;
    f->localize_candidate_distance_cm = 0U;
    f->localize_offset_tenths = LOCALIZE_STEP_TENTHS;
    f->tilt_probe_index = 0U;
    f->localize_level = f->level;
    f->localize_goal_tenths = LimitAngle((int32_t)f->localize_origin_tenths +
        f->localize_direction * (int32_t)f->localize_offset_tenths);
    if (f->localize_goal_tenths == f->localize_origin_tenths) {
        f->localize_direction = -f->localize_direction;
        f->localize_goal_tenths = LimitAngle((int32_t)f->localize_origin_tenths +
            f->localize_direction * (int32_t)f->localize_offset_tenths);
    }
    f->arrived = false;
    f->slew_fraction = 0U;
    f->status.search_range_tenths = LOCALIZE_SEARCH_RANGE_TENTHS;
    Enter(f, SYSTEM_LOCALIZE, now);
}
static void BeginLost(SystemFsm *f, uint32_t now, uint16_t center)
{
    TargetTracking_BeginReacquire(&f->target);
    f->lost_stage = 0U;
    SearchInit(f, center, LOST_SEARCH_RANGE_1_TENTHS);
    Enter(f, SYSTEM_LOST, now);
}
static int8_t TargetSearchDirection(const SystemFsm *f)
{
    int32_t rate = f->target.angular_velocity_tenths_s;
    int32_t magnitude = rate < 0 ? -rate : rate;
    if (f->target.accepted_observations >= TRACK_FILTER_MIN_OBSERVATIONS &&
        magnitude >= (int32_t)LOCALIZE_DIRECTION_MIN_TENTHS_S) {
        return rate < 0 ? -1 : 1;
    }
    return f->target_search_direction < 0 ? -1 : 1;
}
static void ResumeScan(SystemFsm *f, uint32_t now)
{
    f->suppression_active = false;
    SetLevel(f, f->scan_level);
    Enter(f, SYSTEM_SCAN, now);
    f->resume_pending = true;
    f->arrived = false;
    f->cooldown_ms = now; f->cooldown_active = true;
    f->changed_count = 0U; f->radar_motion_count = 0U;
    f->radar_motion_sign = 0;
    f->radar_motion_distance_cm = 0U;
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
    int32_t magnitude = speed < 0 ? -speed : speed;
    return r->present && r->speed_valid &&
        magnitude >= (int32_t)RADAR_MOTION_MIN_CMS &&
        magnitude <= (int32_t)RADAR_MOTION_MAX_CMS;
}
static void UpdateRadarMotionEvidence(SystemFsm *f, const SystemRadar *radar,
                                      bool new_radar, bool radar_ok)
{
    if (!radar_ok) {
        f->radar_motion_count = 0U;
        f->radar_motion_sign = 0;
        f->radar_motion_distance_cm = 0U;
        return;
    }
    if (!new_radar) return;
    if (!RadarMoving(radar)) {
        f->radar_motion_count = 0U;
        f->radar_motion_sign = 0;
        f->radar_motion_distance_cm = 0U;
        return;
    }
    if (!radar->distance_valid || radar->distance_cm == 0U) {
        f->radar_motion_count = 0U;
        f->radar_motion_sign = 0;
        f->radar_motion_distance_cm = 0U;
        return;
    }
    int8_t direction = radar->speed_cms < 0 ? -1 : 1;
    if (f->radar_motion_sign != direction ||
        (f->radar_motion_distance_cm > 0U &&
         AbsDiff(f->radar_motion_distance_cm, radar->distance_cm) > RADAR_RANGE_COHERENCE_CM)) {
        f->radar_motion_sign = direction;
        f->radar_motion_count = 1U;
    } else if (f->radar_motion_count < RADAR_MOTION_CONFIRM_SAMPLES) {
        f->radar_motion_count++;
    }
    f->radar_motion_distance_cm = radar->distance_cm;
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

/* With several TILT rows every row is mapped in one PAN leg (zigzag through
 * the rows); a single row keeps the original two-leg confirmation. */
#define MAP_LEGS (TILT_ROW_COUNT > 1U ? 1U : 2U)

static uint32_t LegStart(const ScanMotion *scan)
{
    return scan->motion_started_ms +
        (scan->phase == TOWER_SCAN_BACKWARD ? SCAN_HALF_CYCLE_MS : 0U);
}

static void BeginMapping(SystemFsm *f)
{
    BackgroundMap_Init(Map(f));
    f->map_started_ms = MAP_LEGS == 1U ? LegStart(&f->scan) : f->scan.motion_started_ms;
    f->status.map_phase = MAP_FIRST_SWEEP;
    f->map_radar_motion = false;
    f->remap_requested = false;
    f->suppression_active = false;
    f->changed_count = 0U;
    f->radar_motion_count = 0U;
    f->radar_motion_sign = 0;
    f->radar_motion_distance_cm = 0U;
    f->status.verify_trigger = 0U;
    f->status.classification = OBJECT_UNKNOWN;
}

static void MapInitialSweeps(SystemFsm *f, const SystemInputs *in, uint32_t now,
                            bool new_lidar, bool lidar_ok)
{
    const uint32_t map_ms = MAP_LEGS * SCAN_HALF_CYCLE_MS;
    const SystemLidar *lidar = &in->lidar;
    uint32_t sample_offset = LidarCommandTime(lidar) - f->map_started_ms;
    if (new_lidar && lidar->orientation_valid && lidar->angle_tenths <= 1800U &&
        AbsDiff(lidar->tilt_tenths, LevelTilt(f->level)) <= ANGLE_UNCERTAINTY_TENTHS &&
        sample_offset < map_ms &&
        (uint32_t)(now - lidar->received_ms) <= LIDAR_MAX_AGE_MS) {
        /* Samples delivered after the reversal still belong to their original
         * pass. Two-leg range consistency rejects moving clutter at freeze. */
        uint32_t pass = sample_offset < SCAN_HALF_CYCLE_MS ? 1U : 2U;
        if (!lidar_ok) {
            /* Oriented and fresh, but no usable return: record empty space
             * (e.g. nothing within 12 m) instead of discarding the bin. */
            BackgroundMap_ObserveEmpty(Map(f), lidar->angle_tenths, pass);
        } else {
            BackgroundMap_Observe(Map(f), lidar->angle_tenths,
                                  lidar->distance_cm, pass, true);
        }
    }
    /* Radar motion during a row's leg may have put a person into that row. */
    if (f->radar_motion_count >= RADAR_MOTION_CONFIRM_SAMPLES) f->map_radar_motion = true;

    uint32_t elapsed = now - f->map_started_ms;
    if (elapsed >= map_ms) {
        if (MAP_LEGS == 1U) BackgroundMap_FreezeSingle(Map(f));
        else BackgroundMap_Freeze(Map(f));
        BackgroundMap_Pack(Map(f), f->rows[f->level]);
        f->rows_mapped |= 1UL << f->level;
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
    f->status.tilt_tenths = LevelTilt(0U);
    f->tilt_goal_tenths = LevelTilt(0U);
    f->scan_level = 0U; f->level = 0U;
    f->tilt_arrived = true; f->tilt_arrived_ms = now - SERVO_SETTLE_MS;
    f->last_update_ms = now; f->entered_ms = now;
    ScanMotion_Init(&f->scan, now);
    BackgroundMap_Init(&f->background);
    TargetTracking_Reset(&f->target);
}
/* Moves the scan to another TILT row: PAN waits at the end of its leg. */
static void ScanToRow(SystemFsm *f, uint8_t level, uint32_t now)
{
    if (level == f->level) return;
    ScanMotion_Pause(&f->scan, now);
    f->scan_level = level;
    SetLevel(f, level);
    f->level_change_pending = true;
}
/* Called at the end of every PAN leg (zigzag) with several TILT rows, or of
 * every cycle with one row. Chooses the row of the next leg:
 *  - mapping: rows 0, 1, ... TILT_ROW_COUNT-1, then the patrol row,
 *  - patrol: the middle row, as long as the radar sees no motion,
 *  - radar search: the other rows, nearest first, one leg each.
 * Returns true if the scan was paused for a TILT move. */
static bool ScanRowDone(SystemFsm *f, const SystemInputs *in, uint32_t now,
                        bool new_lidar, bool lidar_ok)
{
    f->changed_count = 0U;
    if (f->status.map_phase != MAP_FROZEN) {
        MapInitialSweeps(f, in, now, new_lidar, lidar_ok); /* freezes the row */
        if (f->map_radar_motion && f->map_retries < TILT_MAP_MAX_RETRIES) {
            /* Map the same row again in the next leg. */
            f->rows_mapped &= ~(1UL << f->level);
            f->map_retries++;
            BeginMapping(f);
            return false;
        }
        f->map_retries = 0U;
    }
    if (f->status.map_phase == MAP_FROZEN && f->background.frozen &&
        !RowMapped(f, f->level)) {
        /* Working map frozen elsewhere: store it in the matrix. */
        BackgroundMap_Pack(&f->background, f->rows[f->level]);
        f->rows_mapped |= 1UL << f->level;
    }
    if (f->remap_requested) {
        f->rows_mapped = 0U;
        f->remap_requested = false;
        f->radar_search_index = 0U;
        if (f->level == 0U) { BeginMapping(f); return false; }
        ScanToRow(f, 0U, now);
        return true;
    }
    for (uint8_t level = 0U; level < TILT_ROW_COUNT; ++level) {
        if (!RowMapped(f, level)) {
            if (level == f->level) { BeginMapping(f); return false; }
            ScanToRow(f, level, now);
            return true;
        }
    }
    if (TILT_ROW_COUNT == 1U) return false;
    /* All rows mapped: patrol the middle row, or search with the radar. */
    bool radar_active = f->radar_motion_ms != 0U &&
        (uint32_t)(now - f->radar_motion_ms) < RADAR_SEARCH_HOLD_MS;
    uint8_t next = TILT_PATROL_ROW;
    if (radar_active) {
        f->radar_search_index++;
        if (!ProbeLevel(TILT_PATROL_ROW, f->radar_search_index, TILT_ROW_COUNT, &next)) {
            f->radar_search_index = 0U; /* all rows searched: start again */
            next = TILT_PATROL_ROW;
        }
    } else {
        f->radar_search_index = 0U;
    }
    if (next == f->level) return false;
    ScanToRow(f, next, now);
    return true;
}
static void Scan(SystemFsm *f, const SystemInputs *in, uint32_t now,
                 uint32_t dt, bool new_lidar, bool lidar_ok)
{
    if (f->resume_pending) {
        MoveToward(f, f->saved_scan_angle, dt, PAN_MAX_SPEED_TENTHS_S);
        bool tilt_ready = TiltReach(f, LevelTilt(f->level), now, dt);
        if (f->status.pan_tenths == f->saved_scan_angle && !f->arrived) {
            f->arrived = true; f->arrived_ms = now;
        }
        if (tilt_ready && f->arrived && (uint32_t)(now - f->arrived_ms) >= SERVO_SETTLE_MS) {
            ScanMotion_Resume(&f->scan, now);
            f->resume_pending = false;
            /* Allow quiet scanning to recover before another event. */
            f->cooldown_ms = now;
        }
        return;
    }
    if (f->level_change_pending) {
        /* PAN waits at the end of its leg while TILT moves to the next row. */
        if (!TiltReach(f, LevelTilt(f->level), now, dt)) return;
        ScanMotion_Resume(&f->scan, now);
        f->level_change_pending = false;
        if (!RowMapped(f, f->level)) BeginMapping(f);
        else f->status.map_phase = MAP_FROZEN;
    }
    TowerControl_ScanPhase_t previous_phase = f->scan.phase;
    ScanMotion_Update(&f->scan, now);
    f->status.scan_phase = f->scan.phase;
    f->status.pan_tenths = PulseAngle(f->scan.pulse_us);
    if (f->scan.phase == TOWER_SCAN_POSITIONING_START) return;
    if (f->status.map_phase == MAP_POSITIONING) BeginMapping(f);
    bool leg_done = previous_phase != TOWER_SCAN_POSITIONING_START &&
        previous_phase != f->scan.phase;
    bool cycle_done = previous_phase == TOWER_SCAN_BACKWARD &&
        f->scan.phase == TOWER_SCAN_FORWARD;
    if (MAP_LEGS == 1U ? leg_done : cycle_done) {
        if (ScanRowDone(f, in, now, new_lidar, lidar_ok)) return;
    }
    if (f->status.map_phase != MAP_FROZEN) {
        MapInitialSweeps(f, in, now, new_lidar, lidar_ok);
        return;
    }
    bool scan_sample = lidar_ok && FromCurrentScanPass(&f->scan, &in->lidar, now);
    bool changed = scan_sample && BackgroundMap_IsChange(Map(f),
        in->lidar.angle_tenths, in->lidar.distance_cm);
    if (changed && f->radar_search_index > 0U && f->radar_search_distance_cm > 0U &&
        AbsDiff(in->lidar.distance_cm, f->radar_search_distance_cm) > RADAR_SEARCH_RANGE_CM) {
        /* Radar search rows: look for the change at the radar's range. */
        changed = false;
    }
    if (f->suppression_active && (uint32_t)(now - f->suppression_ms) >= LIDAR_REPEAT_SUPPRESSION_MS) {
        f->suppression_active = false;
    }
    /* A return where the map saw only empty space has no surface to compare
     * against, so one noisy return must not start an event: require a longer
     * run of returns at a consistent distance. */
    bool open_change = changed &&
        BackgroundMap_IsOpen(Map(f), in->lidar.angle_tenths);
    if (new_lidar) {
        if (changed) {
            uint16_t coherence_cm = open_change ? EVENT_OPEN_COHERENCE_CM :
                                                  VERIFY_LIDAR_COHERENCE_CM;
            if (f->changed_count &&
                (AbsDiff(in->lidar.angle_tenths, f->last_change_angle) >
                     EVENT_LIDAR_MAX_ANGLE_STEP_TENTHS ||
                 AbsDiff(in->lidar.distance_cm, f->last_change_distance) >
                     coherence_cm)) f->changed_count = 0U;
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
    if (!f->cooldown_active && lidar_trigger) {
        /* A mapped LiDAR foreground hit is the only object lock trigger. */
        ScanMotion_Pause(&f->scan, now);
        f->saved_scan_angle = f->status.pan_tenths;
        f->frozen_angle = f->status.pan_tenths;
        f->status.verify_trigger = VERIFY_SOURCE_LIDAR;
        f->event_lidar_angle = in->lidar.angle_tenths;
        f->event_lidar_distance = in->lidar.distance_cm;
        f->status.classification = OBJECT_UNKNOWN;
        ObjectDetection_Begin(&f->verification, now + SERVO_SETTLE_MS, f->status.verify_trigger);
        Enter(f, SYSTEM_VERIFY, now);
    }
}
static bool HoldForeground(SystemFsm *f, uint32_t now, uint16_t angle_tenths,
                           uint16_t distance_cm, uint32_t measurement_ms,
                           bool restart_tracker)
{
    TargetObservation_t observation = {.valid = true, .evidence = true,
        .angle_tenths = angle_tenths, .distance_cm = distance_cm,
        .received_ms = measurement_ms, .pass_id = ++f->search.pass_id};
    bool had_sample = f->target.has_sample;
    uint16_t previous_angle = f->target.angle_tenths;
    bool accepted = false;
    if (!restart_tracker && f->target.has_sample)
        accepted = TargetTracking_Observe(&f->target, &observation, now);
    if (!accepted) {
        TargetTracking_Reset(&f->target);
        accepted = TargetTracking_Seed(&f->target, &observation, now, 0, false);
    }
    if (!accepted) return false;
    if (had_sample) {
        int32_t delta = (int32_t)observation.angle_tenths - (int32_t)previous_angle;
        if (delta >= (int32_t)ANGLE_UNCERTAINTY_TENTHS) f->target_search_direction = 1;
        else if (delta <= -(int32_t)ANGLE_UNCERTAINTY_TENTHS) f->target_search_direction = -1;
    }
    /* The LiDAR orientation belongs to the measurement timestamp. During a
     * moving LOCALIZE sweep the command has already advanced, so return to the
     * measured bearing before holding the target. */
    uint16_t current_angle = f->status.pan_tenths;
    f->frozen_angle = angle_tenths;
    f->track_settle_until_ms = restart_tracker ? now - SERVO_SETTLE_MS :
        now + ServoTravelMs(current_angle, angle_tenths) + SERVO_SETTLE_MS;
    f->track_missing_count = 0U;
    f->status.classification = OBJECT_SEARCH_LIDAR;
    Enter(f, SYSTEM_TRACK, now);
    return true;
}

static void Verify(SystemFsm *f, const SystemInputs *in, uint32_t now,
                   bool new_lidar, bool lidar_ok)
{
    f->status.pan_tenths = f->frozen_angle;
    uint32_t elapsed = now - f->entered_ms;
    if (elapsed < SERVO_SETTLE_MS) return;
    bool lidar_settled = lidar_ok &&
        (uint32_t)(now - LidarCommandTime(&in->lidar)) <= elapsed &&
        AbsDiff(in->lidar.angle_tenths, f->frozen_angle) <= ANGLE_UNCERTAINTY_TENTHS;
    if (new_lidar && (uint32_t)(now - in->lidar.received_ms) <= LIDAR_MAX_AGE_MS) {
        bool changed = lidar_settled && BackgroundMap_IsChange(Map(f),
            in->lidar.angle_tenths, in->lidar.distance_cm);
        ObjectDetection_AddLidar(&f->verification, in->lidar.measurement_ms,
            in->lidar.distance_cm, lidar_settled, changed);
    }

    if (f->verification.lidar_hits >= VERIFY_MIN_LIDAR_SAMPLES &&
        f->verification.lidar_valid &&
        (uint32_t)(now - f->verification.lidar_ms) <= LIDAR_MAX_AGE_MS) {
        ++f->status.verify_results;
        int8_t direction = f->scan.phase == TOWER_SCAN_BACKWARD ? -1 : 1;
        f->target_search_direction = direction;
        (void)HoldForeground(f, now, f->frozen_angle,
            f->verification.lidar_distance_cm, f->verification.lidar_ms, true);
        return;
    }
    if (elapsed < SERVO_SETTLE_MS + VERIFY_DURATION_MS) return;

    f->status.classification = ObjectDetection_ClassifyAt(&f->verification, now);
    ++f->status.verify_results;
    if (f->status.verify_trigger & VERIFY_SOURCE_LIDAR) {
        int8_t direction = f->scan.phase == TOWER_SCAN_BACKWARD ? -1 : 1;
        f->target_search_direction = direction;
        BeginLocalization(f, now, f->frozen_angle, direction);
    } else {
        ResumeScan(f, now);
    }
}
/* After the PAN search fails at the level where the target was lost, the
 * head returns to the origin bearing and checks the other TILT levels, nearest
 * first, each against its own row of the background map. A change found there
 * is held in TRACK at that level. */
static void LocalizeTilt(SystemFsm *f, const SystemInputs *in, uint32_t now,
                         uint32_t dt, bool new_lidar, bool lidar_ok)
{
    uint16_t bearing = f->localize_goal_tenths;
    MoveToward(f, bearing, dt, SEARCH_SPEED_TENTHS_S);
    uint8_t level;
    if (!ProbeLevel(f->localize_level, f->tilt_probe_index, TILT_LOCALIZE_ROWS, &level)) {
        /* All rows checked: LOST searches at the row of the loss. */
        SetLevel(f, f->localize_level);
        if (TiltReach(f, LevelTilt(f->level), now, dt) && f->status.pan_tenths == bearing)
            BeginLost(f, now, bearing);
        return;
    }
    /* PAN reaches the bearing first, so the dwell starts at the level. */
    if (f->status.pan_tenths != bearing) return;
    SetLevel(f, level);
    if (!TiltReach(f, LevelTilt(level), now, dt)) return;
    if (new_lidar) {
        bool hit = lidar_ok &&
            (uint32_t)(now - in->lidar.received_ms) <= LIDAR_MAX_AGE_MS &&
            TimeReached(LidarCommandTime(&in->lidar), f->tilt_arrived_ms) &&
            AbsDiff(in->lidar.tilt_tenths, LevelTilt(level)) <= ANGLE_UNCERTAINTY_TENTHS &&
            AbsDiff(in->lidar.angle_tenths, bearing) <= ANGLE_UNCERTAINTY_TENTHS &&
            in->lidar.distance_cm > 0U && in->lidar.distance_cm <= TARGET_TRACK_MAX_CM &&
            BackgroundMap_IsChange(Map(f), in->lidar.angle_tenths, in->lidar.distance_cm);
        if (hit && f->localize_hits > 0U &&
            AbsDiff(in->lidar.distance_cm, f->localize_candidate_distance_cm) >
                VERIFY_LIDAR_COHERENCE_CM) f->localize_hits = 0U;
        if (!hit) {
            f->localize_hits = 0U;
        } else if (f->localize_hits++ == 0U) {
            f->localize_candidate_distance_cm = in->lidar.distance_cm;
        }
        if (f->localize_hits >= LOCALIZE_MIN_LIDAR_SAMPLES) {
            uint16_t distance = (uint16_t)(((uint32_t)f->localize_candidate_distance_cm +
                in->lidar.distance_cm + 1U) / 2U);
            if (HoldForeground(f, now, bearing, distance, in->lidar.measurement_ms, false))
                return; /* TILT stays at this level while tracking. */
            f->localize_hits = 0U;
        }
    }
    if ((uint32_t)(now - f->tilt_arrived_ms) >= SERVO_SETTLE_MS + TILT_PROBE_DWELL_MS) {
        f->tilt_probe_index++;
        f->localize_hits = 0U;
    }
}
static void Localize(SystemFsm *f, const SystemInputs *in, uint32_t now,
                     uint32_t dt, bool new_lidar, bool lidar_ok)
{
    if (f->tilt_probe_index > 0U) {
        LocalizeTilt(f, in, now, dt, new_lidar, lidar_ok);
        return;
    }
    MoveToward(f, f->localize_goal_tenths, dt, SEARCH_SPEED_TENTHS_S);
    if (new_lidar && lidar_ok &&
        (uint32_t)(now - in->lidar.received_ms) <= LIDAR_MAX_AGE_MS) {
        bool foreground = in->lidar.distance_cm > 0U &&
            in->lidar.distance_cm <= TARGET_TRACK_MAX_CM &&
            BackgroundMap_IsChange(Map(f), in->lidar.angle_tenths,
                                   in->lidar.distance_cm);
        bool coherent = f->localize_hits == 0U ||
            (AbsDiff(in->lidar.distance_cm, f->localize_candidate_distance_cm) <=
                 VERIFY_LIDAR_COHERENCE_CM &&
             AbsDiff(in->lidar.angle_tenths, f->localize_candidate_angle_tenths) <=
                 EVENT_LIDAR_MAX_ANGLE_STEP_TENTHS);
        if (foreground) {
            if (!coherent) f->localize_hits = 0U;
            if (f->localize_hits == 0U) {
                f->localize_candidate_angle_tenths = in->lidar.angle_tenths;
                f->localize_candidate_distance_cm = in->lidar.distance_cm;
                f->localize_hits = 1U;
            } else if (f->localize_hits < LOCALIZE_MIN_LIDAR_SAMPLES) {
                f->localize_hits++;
            }
            if (f->localize_hits >= LOCALIZE_MIN_LIDAR_SAMPLES) {
                uint16_t angle = (uint16_t)(((uint32_t)f->localize_candidate_angle_tenths +
                    in->lidar.angle_tenths + 1U) / 2U);
                uint16_t distance = (uint16_t)(((uint32_t)f->localize_candidate_distance_cm +
                    in->lidar.distance_cm + 1U) / 2U);
                if (HoldForeground(f, now, angle, distance, in->lidar.measurement_ms, false)) {
                    int32_t displacement = (int32_t)angle - (int32_t)f->localize_origin_tenths;
                    if (displacement >= (int32_t)ANGLE_UNCERTAINTY_TENTHS)
                        f->target_search_direction = 1;
                    else if (displacement <= -(int32_t)ANGLE_UNCERTAINTY_TENTHS)
                        f->target_search_direction = -1;
                    return;
                }
                f->localize_hits = 0U;
            }
        } else {
            f->localize_hits = 0U;
        }
    }

    if (f->status.pan_tenths == f->localize_goal_tenths) {
        /* Probe both sides at the same offset before expanding the search.
         * This prevents a target moving opposite to the first guess from
         * waiting through an entire 30-degree sweep. */
        f->localize_direction = (int8_t)-f->localize_direction;
        if (f->localize_sweeps == 0U) {
            f->localize_sweeps = 1U;
        } else {
            f->localize_sweeps = 0U;
            if (f->localize_offset_tenths >= LOCALIZE_SEARCH_RANGE_TENTHS) {
                uint16_t center = f->target.has_sample ? f->target.angle_tenths :
                                  f->localize_origin_tenths;
                if (TILT_ROW_COUNT > 1U) {
                    f->tilt_probe_index = 1U;
                    f->localize_goal_tenths = LimitAngle(center);
                    f->localize_hits = 0U;
                    f->slew_fraction = 0U;
                } else {
                    BeginLost(f, now, center);
                }
                return;
            }
            uint16_t next_offset = (uint16_t)(f->localize_offset_tenths +
                                               LOCALIZE_STEP_TENTHS);
            f->localize_offset_tenths = next_offset > LOCALIZE_SEARCH_RANGE_TENTHS ?
                LOCALIZE_SEARCH_RANGE_TENTHS : next_offset;
        }
        f->localize_goal_tenths = LimitAngle((int32_t)f->localize_origin_tenths +
            f->localize_direction * (int32_t)f->localize_offset_tenths);
        f->localize_hits = 0U;
        f->slew_fraction = 0U;
    }
}

static void TrackHold(SystemFsm *f, const SystemInputs *in, uint32_t now,
                      bool new_lidar, bool lidar_ok)
{
    f->status.pan_tenths = f->frozen_angle;
    if (new_lidar && TimeReached(LidarCommandTime(&in->lidar),
                                 f->track_settle_until_ms)) {
        bool settled_sample = lidar_ok &&
            AbsDiff(in->lidar.angle_tenths, f->frozen_angle) <= ANGLE_UNCERTAINTY_TENTHS &&
            TimeReached(LidarCommandTime(&in->lidar), f->track_settle_until_ms);
        bool foreground = settled_sample && in->lidar.distance_cm > 0U &&
            in->lidar.distance_cm <= TARGET_TRACK_MAX_CM &&
            BackgroundMap_IsChange(Map(f), in->lidar.angle_tenths,
                                   in->lidar.distance_cm);
        if (foreground) {
            f->track_missing_count = 0U;
            f->target.distance_cm = in->lidar.distance_cm;
        } else if (f->track_missing_count < TRACK_LOST_SAMPLES) {
            f->track_missing_count++;
        }
        if (f->track_missing_count >= TRACK_LOST_SAMPLES) {
            BeginLocalization(f, now, f->frozen_angle, TargetSearchDirection(f));
            return;
        }
    }
    if ((uint32_t)(now - f->last_lidar_ms) > TRACK_SENSOR_STALE_MS) {
        BeginLocalization(f, now, f->frozen_angle, TargetSearchDirection(f));
    }
}
/* Returns true when accepting a cluster changed the search sector. */
static bool CompleteCluster(SystemFsm *f, uint32_t now)
{
    if (f->search.hits >= SEARCH_MIN_HITS) {
        uint32_t observation_pass = f->search.pass_id;
        if (f->status.state == SYSTEM_TRACK) {
            observation_pass = ++f->search.pass_id;
        }
        TargetObservation_t o = {.valid = true, .evidence = true,
            .angle_tenths = (uint16_t)(f->search.angle_sum / f->search.hits),
            .distance_cm = (uint16_t)(f->search.distance_sum / f->search.hits),
            .received_ms = f->search.first_hit_ms + f->search.time_sum / f->search.hits,
            .pass_id = observation_pass};
        bool had_candidate = f->target.has_sample;
        uint32_t previous_ms = f->target.last_received_ms;
        uint16_t previous_angle = f->target.angle_tenths;
        bool confirmed;
        if (f->status.state == SYSTEM_LOST) {
            TargetTracking_Reset(&f->target);
            confirmed = TargetTracking_Seed(&f->target, &o, now, 0, false);
        } else {
            confirmed = TargetTracking_Observe(&f->target, &o, now);
        }
        bool accepted = f->target.has_sample && (!had_candidate || previous_ms != f->target.last_received_ms);
        if (accepted && had_candidate) {
            int32_t angle_delta = (int32_t)f->target.angle_tenths - (int32_t)previous_angle;
            if (angle_delta >= (int32_t)ANGLE_UNCERTAINTY_TENTHS)
                f->target_search_direction = 1;
            else if (angle_delta <= -(int32_t)ANGLE_UNCERTAINTY_TENTHS)
                f->target_search_direction = -1;
        }
        if (confirmed && f->status.state != SYSTEM_TRACK &&
            f->status.state == SYSTEM_LOST) {
            /* The cluster is centered on measured LiDAR bearings; the PAN
             * command may have moved beyond it while the cluster was formed. */
            f->frozen_angle = o.angle_tenths;
            f->track_settle_until_ms = now +
                ServoTravelMs(f->status.pan_tenths, o.angle_tenths) + SERVO_SETTLE_MS;
            f->track_missing_count = 0U;
            Enter(f, SYSTEM_TRACK, now);
            return true;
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
        BackgroundMap_IsChange(Map(f), in->lidar.angle_tenths, in->lidar.distance_cm);
    /* No map -> no invented bearing. Only foreground changes supported by
     * the frozen map (a confirmed surface or confirmed empty space) can seed a track. Radar alone cannot supply evidence. */
    if (candidate) {
        if (f->search.hits && (AbsDiff(in->lidar.distance_cm, f->search.candidate_distance) >
            VERIFY_LIDAR_COHERENCE_CM || (uint32_t)(in->lidar.received_ms -
            f->search.last_hit_ms) > LIDAR_MAX_AGE_MS) && CompleteCluster(f, now)) return;
        f->search.candidate_distance = in->lidar.distance_cm;
        if (!f->search.hits) f->search.first_hit_ms = in->lidar.received_ms;
        f->search.hits++;
        f->search.time_sum += in->lidar.received_ms - f->search.first_hit_ms;
        f->search.angle_sum += in->lidar.angle_tenths;
        f->search.distance_sum += in->lidar.distance_cm;
        f->search.last_hit_ms = in->lidar.received_ms;
        if (f->status.state == SYSTEM_TRACK && f->search.hits >= SEARCH_MIN_HITS) {
            if (CompleteCluster(f, now)) return;
        }
    } else if ((new_lidar && f->search.hits) ||
               (f->search.hits && (uint32_t)(now - f->search.last_hit_ms) > SERVO_SETTLE_MS)) {
        if (CompleteCluster(f, now)) return;
    }
    /* SEARCH is used only by LOST. TRACK is deliberately stationary: the
     * LiDAR beam stays on the last foreground bearing until it is lost. */
    uint16_t end = f->search.forward ? f->search.max_angle : f->search.min_angle;
    MoveToward(f, end, dt, SEARCH_SPEED_TENTHS_S);
    if (f->status.pan_tenths == end) {
        if (CompleteCluster(f, now)) return;
        f->search.forward = !f->search.forward;
        f->search.pass_id++;
    }
}
void SystemFsm_Update(SystemFsm *f, const SystemInputs *in, uint32_t now)
{
    uint32_t dt = now - f->last_update_ms; f->last_update_ms = now;
    /* A LiDAR sample counts only if it was taken at the TILT level in use:
     * every map row belongs to one level. */
    bool lidar_ok = LidarValid(in, now) &&
        AbsDiff(in->lidar.tilt_tenths, LevelTilt(f->level)) <= ANGLE_UNCERTAINTY_TENTHS;
    bool radar_ok = RadarFresh(in, now);
    bool new_lidar = in->lidar.has_sample && (!f->have_lidar || f->last_lidar_ms != in->lidar.received_ms);
    bool new_radar = in->radar.has_sample && (!f->have_radar || f->last_radar_ms != in->radar.received_ms);
    if (!lidar_ok || (f->have_lidar && (uint32_t)(now - f->last_lidar_ms) > LIDAR_MAX_AGE_MS))
        f->changed_count = 0U;
    if (!radar_ok || (f->have_radar && (uint32_t)(now - f->last_radar_ms) > RADAR_MAX_AGE_MS)) {
        f->radar_motion_count = 0U;
        f->radar_motion_sign = 0;
        f->radar_motion_distance_cm = 0U;
    }
    if (new_lidar) { f->last_lidar_ms = in->lidar.received_ms; f->have_lidar = true; }
    if (new_radar) { f->last_radar_ms = in->radar.received_ms; f->have_radar = true; }
    UpdateRadarMotionEvidence(f, &in->radar, new_radar, radar_ok);
    if (f->radar_motion_count >= RADAR_MOTION_CONFIRM_SAMPLES &&
        f->status.map_phase == MAP_FROZEN) {
        /* Remembered for the radar search through the TILT rows. */
        f->radar_motion_ms = now != 0U ? now : 1U;
        f->radar_search_distance_cm = f->radar_motion_distance_cm;
    }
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
    case SYSTEM_SCAN: Scan(f, in, now, dt, new_lidar, lidar_ok); break;
    case SYSTEM_VERIFY: Verify(f, in, now, new_lidar, lidar_ok); break;
    case SYSTEM_LOCALIZE:
        Localize(f, in, now, dt, new_lidar, lidar_ok);
        break;
    case SYSTEM_TRACK:
        TrackHold(f, in, now, new_lidar, lidar_ok);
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
    f->status.background_points = BackgroundMap_ConfirmedCount(Map(f));
    f->status.background_ready = BackgroundMap_IsReady(Map(f));
    BackgroundPoint background_here = {0};
    f->status.background_here_valid = BackgroundMap_Get(Map(f),
        f->status.pan_tenths, &background_here);
    f->status.background_here_distance_cm = f->status.background_here_valid ?
        background_here.distance_cm : 0U;
    f->status.background_confidence = background_here.confidence;
    f->status.target_valid = f->target.confirmed &&
        (f->status.state == SYSTEM_TRACK ||
         (f->status.state == SYSTEM_LOCALIZE && f->localize_had_target));
    f->status.target_observations = f->target.accepted_observations;
    f->status.filter_guidance_active = f->status.state == SYSTEM_TRACK &&
        f->target.accepted_observations >= TRACK_FILTER_MIN_OBSERVATIONS;
    f->status.target_tenths = f->target.angle_tenths;
    f->status.target_distance_cm = f->target.distance_cm;
    TargetEstimate_t estimate;
    uint32_t prediction_time = f->status.state == SYSTEM_TRACK ?
        now + TARGET_STEERING_LEAD_MS : now;
    f->status.estimate_valid = f->status.target_valid &&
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
    case SYSTEM_LOCALIZE: return "LOCALIZE";
    case SYSTEM_TRACK: return "TRACK";
    case SYSTEM_LOST: return "LOST";
    default: return "UNKNOWN";
    }
}
const char *SystemFsm_ClassificationName(ObjectClassification c) { return ObjectDetection_Name(c); }
