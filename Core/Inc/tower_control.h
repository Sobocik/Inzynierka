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
    SystemStatus system;
} TowerControl_State_t;
bool TowerControl_Create(void);
void TowerControl_Task(void *argument);
bool TowerControl_GetState(TowerControl_State_t *state);
bool TowerControl_GetOrientation(uint32_t measurement_ms, uint16_t *pan, uint16_t *tilt);
const char *TowerControl_StateName(SystemState state);
const char *TowerControl_ScanPhaseName(TowerControl_ScanPhase_t phase);
#endif
