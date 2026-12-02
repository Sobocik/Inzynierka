#ifndef TOWER_CONTROL_H
#define TOWER_CONTROL_H
#include "system_fsm.h"
#define TOWER_CONTROL_UPDATE_MS CONTROL_PERIOD_MS
#define TOWER_SCAN_SWEEP_MS SCAN_HALF_CYCLE_MS
typedef SystemState TowerControl_SystemState_t;
#define TOWER_STATE_SCANNING SYSTEM_SCAN
typedef struct {
    SystemState state;
    TowerControl_ScanPhase_t scan_phase;
    uint16_t pulse_us, target_us, angle_tenths;
    bool started;
    bool actuator_fault;
    uint32_t pwm_errors, diagnostic_drops;
    uint32_t control_max_gap_ms, control_late_ticks;
    /* Parsed frames overwritten in sensor latest-value mailboxes before a
     * TowerTask snapshot. This is not on-wire frame loss. */
    uint32_t lidar_mailbox_skips, radar_mailbox_skips;
    SystemStatus system;
} TowerControl_State_t;

#define TOWER_EVENT_QUEUE_CAPACITY 16U
typedef enum {
    TOWER_EVENT_START,
    TOWER_EVENT_STATE,
    TOWER_EVENT_VERIFY,
    TOWER_EVENT_CANDIDATE,
    TOWER_EVENT_TARGET,
    TOWER_EVENT_MAP,
    TOWER_EVENT_ACTUATOR_FAULT
} TowerControl_EventKind_t;

/* Each event owns a snapshot; deferred UART printing must not inspect mutable
 * FSM data. Only TowerTask produces, only the telemetry task consumes. */
typedef struct {
    TowerControl_EventKind_t kind;
    uint32_t sequence, at_ms, previous_state_ms, detail;
    SystemState previous_state;
    SystemStatus system;
} TowerControl_Event_t;
bool TowerControl_Create(void);
void TowerControl_Task(void *argument);
bool TowerControl_GetState(TowerControl_State_t *state);
/* Thread-context request, not an ISR API. The owner schedules a remap at the
 * next safe 0-degree SCAN boundary; repeated queued requests are coalesced.
 * Queue acceptance does not mean mapping has already restarted. */
bool TowerControl_RequestBackgroundRemap(void);
/* Consumer may block for timeout_ms. The control producer always uses zero wait. */
bool TowerControl_WaitEvent(TowerControl_Event_t *event, uint32_t timeout_ms);
bool TowerControl_GetOrientation(uint32_t measurement_ms, uint16_t *pan, uint16_t *tilt);
const char *TowerControl_StateName(SystemState state);
const char *TowerControl_ScanPhaseName(TowerControl_ScanPhase_t phase);
#endif
