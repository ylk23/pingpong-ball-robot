#include "continuous.h"
#include <stddef.h>

static Drive finish(Continuous *s, SessionState end, Phase reason, uint32_t now) {
    s->state=end;
    s->ball.phase=reason;
    s->ball.key_state=0;
    s->ball.edge=now;
    target_reset(&s->target);
    return STOP;
}

Drive continuous_step(Continuous *s, uint32_t now, unsigned down, Phase fault,
                      const VisionFrame *frame) {
    Approach *a=&s->ball;
    if (frame && !(frame->status & 1)) fault=INVALID_FRAME;
    if (s->state!=LOOK && s->state!=RUN_BALL && s->state!=SETTLE && s->state!=SCAN && s->state!=VERIFY_BALL) {
        /* Reuse the original release-to-start debounce only while stopped. */
        approach_step(a,now,down,fault,NULL);
        if (a->phase==WAIT_FRAME) {
            *s=(Continuous){.state=LOOK,.start=now};
        }
        return STOP;
    }
    if (down) return finish(s,ABORTED,KEY_STOP,now);
    if (fault!=IDLE) return finish(s,ABORTED,fault,now);
    if (now-s->start>=SESSION_MS) return finish(s,TIME_END,IDLE,now);

    if (s->state==SETTLE) {
        if (now-s->stopped>=SETTLE_MS) {
            target_reset(&s->target);
            *a=(Approach){0};
            s->empty=0;
            s->state=LOOK;
        }
        return STOP; /* Discard even a frame on the transition itself. */
    }
    if (s->state==SCAN || s->state==VERIFY_BALL) {
        if (now-s->scan.start>=SEARCH_MS) return finish(s,SEARCH_TIMEOUT,IDLE,now);
        if (!search_update(&s->scan,now)) return finish(s,IMU_ERROR,IDLE,now);
        if (s->state==SCAN && frame && frame->count) {
            s->state=VERIFY_BALL;
            s->stopped=now;
            return STOP;
        }
        if (s->state==VERIFY_BALL) {
            /* Include coasting yaw. Only a new post-settle frame can decide. */
            if (now-s->stopped<SETTLE_MS || !frame) return STOP;
            if (frame->count) {
                target_reset(&s->target);
                s->state=LOOK; /* Reuse acquisition below with this frame. */
            } else {
                s->state=SCAN; /* Resume with the same angle and deadline. */
            }
        }
        if (s->state==SCAN) {
            if (s->scan.degrees>=SEARCH_DEG) return finish(s,EMPTY_END,IDLE,now);
            return LEFT;
        }
    }
    if (s->state==LOOK) {
        if (!frame) return STOP;
        if (!frame->count) {
            if (!s->empty) {
                s->empty=1;
                s->empty_since=now;
            }
            if (now-s->empty_since>=EMPTY_MS) {
                if (!search_begin(&s->scan,now)) return finish(s,IMU_ERROR,IDLE,now);
                s->state=SCAN;
                return LEFT;
            }
            return STOP;
        }
        *a=(Approach){.phase=WAIT_FRAME,.start=now,.turn_start=now};
        s->state=RUN_BALL;
    }
    if (frame) target_update(&s->target,frame);
    Drive drive=approach_step(a,now,0,IDLE,frame ? &s->target : NULL);
    if (a->phase==DONE) {
        if (++s->completed>=ACTION_LIMIT) return finish(s,COUNT_END,DONE,now);
        s->state=SETTLE;
        s->stopped=now;
        return STOP;
    }
    if (a->phase<WAIT_FRAME || a->phase>FINAL_RUN)
        return finish(s,ABORTED,a->phase,now);
    return drive;
}

