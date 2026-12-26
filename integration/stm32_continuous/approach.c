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
    /* WAIT_FRAME can follow either a turn or a straight-line dropout.
       Only allow a new position after an actual turn. Never reset turn_start. */
    if (a->turning) {
        if (t->state!=TARGET_LOCKED || t->last.color!=a->last.color) {
            a->verify=1;
            return WAIT_FRAME;
        }
    } else {
        if (t->state==TARGET_NONE && a->tracked) return TARGET_LOST;
        if (t->state!=TARGET_LOCKED) return WAIT_FRAME;
    }
    Ball b=t->last;
    int jumped=a->tracked && !same_ball(a->last,b);
    if (jumped && !a->turning) return TARGET_LOST;
    a->last=b;
    a->tracked=1;
    float d=range_mm(b.cy);
    if (d<535 || d>2500) return INVALID_FRAME;
    /* A new lock is tentative until another fresh matching observation.
       Keep STOP latched throughout the recheck, even at handoff range. */
    if (a->turning && (a->verify || jumped)) {
        a->verify=0;
        return WAIT_FRAME;
    }
    int ex=(int)b.cx-160;
    if (a->phase==ADVANCE) {
        if (ex < -REALIGN_PX || ex > REALIGN_PX) return WAIT_FRAME;
        return d<=HANDOFF_MM ? FINAL_RUN : ADVANCE;
    }
    if (ex < -ALIGN_BAND_PX) return TURN_LEFT;
    if (ex > ALIGN_BAND_PX) return TURN_RIGHT;
    if (a->phase!=WAIT_FRAME) return WAIT_FRAME;
    return d<=HANDOFF_MM ? FINAL_RUN : ADVANCE;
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
    if (a->phase<WAIT_FRAME || a->phase>FINAL_RUN) {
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
    else if (a->phase==FINAL_RUN) {
        /* Empty images and other balls have no steering authority here.
           Keep checking link health, KEY1 and both encoder channels. */
        if (fresh && fresh->state==TARGET_INVALID) next=INVALID_FRAME;
        else if (now-a->sample>=SAMPLE_MS) {
            Phase error=sample(a,now);
            int32_t dl=a->lf-a->base_lf, dr=a->rf-a->base_rf;
            a->final_mm=mean_x_mm(dl,dr);
            if (error!=IDLE) next=error;
            else if (dl < -100 || dr < -100) next=ENCODER_ERROR;
            else if (a->final_mm>=FINAL_MM) next=DONE;
        }
    } else if (a->phase!=ADVANCE && now-a->turn_start>=ALIGN_LIMIT_MS) next=ALIGN_TIMEOUT;
    else if (fresh) next=observe(a,fresh);

    if (a->phase==ADVANCE) {
        /* Include the partial sample up to the handoff, even below 20 ms. */
        if (now-a->sample>=SAMPLE_MS || next!=ADVANCE) {
            Phase error=sample(a,now);
            if (error!=IDLE && next<=FINAL_RUN) next=error;
        }
        if (next==WAIT_FRAME) a->turn_start=now;
    } else if (a->phase!=FINAL_RUN && (next==ADVANCE || next==FINAL_RUN)) {
        encoder_front_sync();
        a->sample=a->lf_ms=a->rf_ms=now;
    }
    if (next==FINAL_RUN && a->phase!=FINAL_RUN) {
        a->base_lf=a->lf;
        a->base_rf=a->rf;
    }
    if (next==TURN_LEFT || next==TURN_RIGHT) a->turning=1;
    else if (next!=WAIT_FRAME) a->turning=a->verify=0;
    a->phase=next;
    return (next==ADVANCE || next==FINAL_RUN) ? FORWARD : next==TURN_LEFT ? LEFT :
           next==TURN_RIGHT ? RIGHT : STOP;
}

