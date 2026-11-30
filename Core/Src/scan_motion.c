#include "scan_motion.h"
#include "system_config.h"

_Static_assert(PAN_PWM_MIN_US < PAN_PWM_CENTER_US && PAN_PWM_CENTER_US < PAN_PWM_MAX_US,
    "Scan requires MIN < CENTER < MAX");
_Static_assert(SCAN_HALF_CYCLE_MS > 0U && SCAN_HALF_CYCLE_MS <= UINT32_MAX / 2U,
    "Scan duration is invalid");
_Static_assert((uint64_t)(PAN_PWM_MAX_US - PAN_PWM_MIN_US) * SCAN_HALF_CYCLE_MS +
    SCAN_HALF_CYCLE_MS / 2U <= UINT32_MAX, "Scan interpolation overflows");

/* Original time-based scan, extracted from tower_control.c for host testing.
 * Pauses move only its time origin; interpolation and the 8 s legs are retained. */
static uint16_t Interpolate(uint16_t start, uint16_t end, uint32_t elapsed, uint32_t duration)
{
    if (elapsed >= duration) return end;
    uint32_t delta = start < end ? end - start : start - end;
    uint32_t offset = (delta * elapsed + duration / 2U) / duration;
    return (uint16_t)(start < end ? start + offset : start - offset);
}
void ScanMotion_Init(ScanMotion *s, uint32_t now)
{
    *s = (ScanMotion){.pulse_us = PAN_PWM_CENTER_US,
        .phase = TOWER_SCAN_POSITIONING_START, .motion_started_ms = now};
}
void ScanMotion_Update(ScanMotion *s, uint32_t now)
{
    if (s->paused) return;
    uint32_t elapsed = now - s->motion_started_ms;
    if (s->phase == TOWER_SCAN_POSITIONING_START) {
        const uint32_t span = PAN_PWM_MAX_US - PAN_PWM_MIN_US;
        const uint32_t positioning = ((PAN_PWM_CENTER_US - PAN_PWM_MIN_US) *
            SCAN_HALF_CYCLE_MS + span / 2U) / span;
        if (elapsed < positioning) {
            s->pulse_us = Interpolate(PAN_PWM_CENTER_US, PAN_PWM_MIN_US, elapsed, positioning);
            return;
        }
        s->motion_started_ms += positioning;
        elapsed -= positioning;
    }
    uint32_t cycle = 2U * SCAN_HALF_CYCLE_MS;
    uint32_t within = elapsed % cycle;
    uint32_t previous = (uint32_t)s->phase;
    s->motion_started_ms += elapsed - within;
    s->phase = within < SCAN_HALF_CYCLE_MS ? TOWER_SCAN_FORWARD : TOWER_SCAN_BACKWARD;
    if (previous != (uint32_t)s->phase || elapsed >= cycle) s->pass_id++;
    if (s->phase == TOWER_SCAN_FORWARD)
        s->pulse_us = Interpolate(PAN_PWM_MIN_US, PAN_PWM_MAX_US, within, SCAN_HALF_CYCLE_MS);
    else
        s->pulse_us = Interpolate(PAN_PWM_MAX_US, PAN_PWM_MIN_US,
            within - SCAN_HALF_CYCLE_MS, SCAN_HALF_CYCLE_MS);
}
void ScanMotion_Pause(ScanMotion *s, uint32_t now)
{
    if (!s->paused) { ScanMotion_Update(s, now); s->paused_ms = now; s->paused = true; }
}
void ScanMotion_Resume(ScanMotion *s, uint32_t now)
{
    if (s->paused) { s->motion_started_ms += now - s->paused_ms; s->paused = false; }
}
