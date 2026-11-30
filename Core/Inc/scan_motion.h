#ifndef SCAN_MOTION_H
#define SCAN_MOTION_H
#include <stdbool.h>
#include <stdint.h>
typedef enum {
    TOWER_SCAN_POSITIONING_START,
    TOWER_SCAN_FORWARD,
    TOWER_SCAN_BACKWARD
} TowerControl_ScanPhase_t;
typedef struct {
    uint16_t pulse_us;
    TowerControl_ScanPhase_t phase;
    uint32_t motion_started_ms, paused_ms, pass_id;
    bool paused;
} ScanMotion;
void ScanMotion_Init(ScanMotion *scan, uint32_t now_ms);
void ScanMotion_Update(ScanMotion *scan, uint32_t now_ms);
void ScanMotion_Pause(ScanMotion *scan, uint32_t now_ms);
void ScanMotion_Resume(ScanMotion *scan, uint32_t now_ms);
#endif
