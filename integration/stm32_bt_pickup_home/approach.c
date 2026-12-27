#include "approach.h"
#include "range.h"

enum { DISARMED, READY, PRESSED };

/* The shared tracker can acquire another ball on miss #3. Check continuity
   against the last observed ball even if it reports LOCK on that frame. */
static int same_ball(Ball old, Ball b) {
    return target_ball_continuous(old, b);
}

static Phase observe(Approach *a, const TargetManager *t) {
    if (t->state==TARGET_INVALID) return INVALID_FRAME;
    /* CRITICAL FIX: When 3 consecutive frames have 0 balls anywhere in view (TARGET_NONE),
       return TARGET_LOST immediately even if a->turning==1! Previously a->turning trapped
       the robot in WAIT_FRAME (STOP) for the full 6000 ms ALIGN_LIMIT_MS on an empty floor! */
    if (t->state==TARGET_NONE && a->tracked) return TARGET_LOST;
    if (a->turning) {
        if (t->state!=TARGET_LOCKED) {
            a->verify=1;
            return WAIT_FRAME;
        }
        if (t->last.color!=a->last.color) {
            /* Original target vanished and a ball of the other color is visible: switch cleanly
               after 1 stationary verification frame instead of freezing 6 seconds. */
            a->last=t->last;
            a->verify=0;
            return WAIT_FRAME;
        }
    } else {
        if (t->state!=TARGET_LOCKED) return WAIT_FRAME;
    }
    Ball b=t->last;
    int jumped=a->tracked && !same_ball(a->last,b);
    if (jumped && !a->turning) return TARGET_LOST;
    a->last=b;
    a->tracked=1;
    float d=range_mm(b.cy);
    if (d<480.0f || d>3000.0f) return TARGET_LOST;
    /* A new lock is tentative until another fresh matching observation.
       Keep STOP latched throughout the recheck, even at handoff range. */
    if (a->turning && (a->verify || jumped)) {
        a->verify=0;
        return WAIT_FRAME;
    }
    int ex=(int)b.cx-160;
    int align_px=align_half_band_px(b.cy);
    int realign_px=realign_half_band_px(b.cy);
    if (a->phase==ADVANCE) {
        if (ex < -realign_px || ex > realign_px) return WAIT_FRAME;
        return d<=HANDOFF_MM ? FINAL_RUN : ADVANCE;
    }
    if (ex < -align_px) return TURN_LEFT;
    if (ex > align_px) return TURN_RIGHT;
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
    if (a->lf < -400 && a->rf < -400) return ENCODER_ERROR;
    if (now-a->lf_ms>=STALL_MS && now-a->rf_ms>=STALL_MS) return STALL;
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
           Check FINAL_MM completion BEFORE DIST_LIMIT so far (>1.6m) balls never abort! */
        if (fresh && fresh->state==TARGET_INVALID) next=INVALID_FRAME;
        else if (now-a->sample>=SAMPLE_MS) {
            Phase error=sample(a,now);
            int32_t dl=a->lf-a->base_lf, dr=a->rf-a->base_rf;
            a->final_mm=mean_x_mm(dl,dr);
            if (dl < -400 && dr < -400) next=ENCODER_ERROR;
            else if (a->final_mm>=FINAL_MM) next=DONE;
            else if (error!=IDLE && error!=DIST_LIMIT) next=error;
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
