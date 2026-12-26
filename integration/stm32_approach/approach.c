#include "approach.h"
#include "range.h"

enum { DISARMED, READY, PRESSED };

/* The shared tracker can acquire another ball on miss #3. Check continuity
   against the last observed ball even if it reports LOCK on that frame. */
static int same_ball(Ball old, Ball b) {
    int dx=(int)b.cx-old.cx, dy=(int)b.cy-old.cy;
    return old.color==b.color && dx*dx+dy*dy<=TARGET_RADIUS_PX*TARGET_RADIUS_PX;
}

static Phase observe(Approach *a, const TargetManager *t) {
    if (t->state==TARGET_INVALID) return INVALID_FRAME;
    if (t->state==TARGET_NONE && a->tracked) return TARGET_LOST;
    if (t->state!=TARGET_LOCKED) return WAIT_FRAME;
    Ball b=t->last;
    if (a->tracked && !same_ball(a->last,b)) return TARGET_LOST;
    a->last=b;
    a->tracked=1;
    float d=range_mm(b.cy);
    if (d<535 || d>2500) return INVALID_FRAME;
    int ex=(int)b.cx-160;
    if (a->phase==ADVANCE) {
        if (d<=STOP_MM) return DONE;
        return ex < -REALIGN_PX || ex > REALIGN_PX ? WAIT_FRAME : ADVANCE;
    }
    if (ex < -ALIGN_BAND_PX) return TURN_LEFT;
    if (ex > ALIGN_BAND_PX) return TURN_RIGHT;
    if (d<=STOP_MM) return DONE;
    /* Stop a turning chassis before checking alignment on a new frame. */
    return a->phase==WAIT_FRAME ? ADVANCE : WAIT_FRAME;
}

static Phase sample(Approach *a, uint32_t now) {
    encoder_front_counts_t ticks;
    if (!encoder_front_sample(&ticks)) return ENCODER_ERROR;
    a->sample=now;
    a->lf+=ticks.lf_count;
    a->rf+=ticks.rf_count;
    a->mm=mean_x_mm(a->lf,a->rf);
    if (ticks.lf_count) a->lf_ms=now;
    if (ticks.rf_count) a->rf_ms=now;
    if (a->lf < -100 || a->rf < -100) return ENCODER_ERROR;
    if (now-a->lf_ms>=STALL_MS || now-a->rf_ms>=STALL_MS) return STALL;
    return a->mm>=MAX_MM ? DIST_LIMIT : IDLE;
}

Drive approach_step(Approach *a, uint32_t now, unsigned down, Phase fault,
                    const TargetManager *fresh) {
    if (down!=a->down) {
        a->edge=now;
        a->down=down;
    }
    if (a->phase<WAIT_FRAME || a->phase>ADVANCE) {
        /* Same KEY1 press/release handling as stm32_align. */
        if (now-a->edge>=KEY_FILTER_MS) {
            if (a->key_state==DISARMED && !down) a->key_state=READY;
            else if (a->key_state==READY && down) a->key_state=PRESSED;
            else if (a->key_state==PRESSED && !down) {
                *a=(Approach){.start=now,.turn_start=now,.edge=now,
                              .phase=fault==IDLE ? WAIT_FRAME : fault};
            }
        }
        return STOP;
    }
    Phase next=a->phase;
    if (down) next=KEY_STOP;
    else if (fault!=IDLE) next=fault;
    else if (now-a->start>=TASK_MS) next=TASK_TIMEOUT;
    else if (a->phase!=ADVANCE && now-a->turn_start>=ALIGN_LIMIT_MS) next=ALIGN_TIMEOUT;
    else if (fresh) next=observe(a,fresh);

    if (a->phase==ADVANCE) {
        if (now-a->sample>=SAMPLE_MS || next!=ADVANCE) {
            Phase error=sample(a,now);
            if (error!=IDLE && next<=ADVANCE) next=error;
        }
        if (next==WAIT_FRAME) a->turn_start=now;
    } else if (next==ADVANCE) {
        encoder_front_sync();
        a->sample=a->lf_ms=a->rf_ms=now;
    }
    a->phase=next;
    return next==ADVANCE ? FORWARD : next==TURN_LEFT ? LEFT :
           next==TURN_RIGHT ? RIGHT : STOP;
}
