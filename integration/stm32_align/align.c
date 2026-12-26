#include "align.h"

enum { DISARMED, READY, PRESSED };

Drive align_step(Align *a, uint32_t now, unsigned down, Phase fault,
                 const TargetManager *fresh) {
    if (down != a->down) {
        a->edge = now;
        a->down = down;
    }
    int active = a->phase == WAIT_FRAME || a->phase == TURN_LEFT ||
                 a->phase == TURN_RIGHT;
    if (active) {
        /* Stop on raw press. Require release and a new full click to restart. */
        if (down) a->phase = KEY_STOP;
        else if (fault != IDLE) a->phase = fault;
        else if (now - a->start >= ALIGN_LIMIT_MS) a->phase = TASK_TIMEOUT;
        else if (fresh) {
            if (fresh->state == TARGET_INVALID) a->phase = INVALID_FRAME;
            else if (fresh->state != TARGET_LOCKED) a->phase = WAIT_FRAME;
            else {
                int ex = (int)fresh->last.cx - 160;
                a->phase = ex < -ALIGN_BAND_PX ? TURN_LEFT :
                           ex > ALIGN_BAND_PX ? TURN_RIGHT : DONE;
            }
        }
    } else if (now - a->edge >= KEY_FILTER_MS) {
        if (a->key_state == DISARMED && !down) a->key_state = READY;
        else if (a->key_state == READY && down) a->key_state = PRESSED;
        else if (a->key_state == PRESSED && !down) {
            a->key_state = DISARMED;
            a->start = now;
            a->phase = fault == IDLE ? WAIT_FRAME : fault;
        }
    }
    return a->phase == TURN_LEFT ? LEFT : a->phase == TURN_RIGHT ? RIGHT : STOP;
}
