#include "motion_history.h"
_Static_assert(ORIENTATION_HISTORY_SIZE > 0U && ORIENTATION_HISTORY_SIZE <= UINT16_MAX,
    "Invalid orientation history size");
void MotionHistory_Record(MotionHistory *h, uint32_t ms, uint16_t pan, uint16_t tilt)
{
    h->points[h->next] = (MotionPoint){ms, pan, tilt};
    h->next = (uint16_t)((h->next + 1U) % ORIENTATION_HISTORY_SIZE);
    if (h->count < ORIENTATION_HISTORY_SIZE) h->count++;
}
bool MotionHistory_Get(const MotionHistory *h, uint32_t ms, uint16_t *pan, uint16_t *tilt)
{
    for (uint16_t n = 0; n < h->count; ++n) {
        uint16_t i = (uint16_t)((h->next + ORIENTATION_HISTORY_SIZE - 1U - n) % ORIENTATION_HISTORY_SIZE);
        uint32_t age = ms - h->points[i].ms;
        if (age <= ORIENTATION_MAX_GAP_MS) {
            *pan = h->points[i].pan; *tilt = h->points[i].tilt; return true;
        }
        if (age < INT32_MAX) return false; /* requested point is too old */
    }
    return false;
}
