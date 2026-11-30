#ifndef MOTION_HISTORY_H
#define MOTION_HISTORY_H
#include <stdbool.h>
#include <stdint.h>
#include "system_config.h"
typedef struct { uint32_t ms; uint16_t pan, tilt; } MotionPoint;
typedef struct { MotionPoint points[ORIENTATION_HISTORY_SIZE]; uint16_t next, count; } MotionHistory;
void MotionHistory_Record(MotionHistory *history, uint32_t ms, uint16_t pan, uint16_t tilt);
bool MotionHistory_Get(const MotionHistory *history, uint32_t ms, uint16_t *pan, uint16_t *tilt);
#endif
