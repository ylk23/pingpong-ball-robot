#include <stddef.h>
#include "target_manager.h"

void target_reset(TargetManager *t) {
    *t = (TargetManager){0};
}

int target_ball_continuous(Ball old_b, Ball new_b) {
    if (old_b.color != new_b.color) return 0;
    int dx = (int)new_b.cx - (int)old_b.cx;
    int dy = (int)new_b.cy - (int)old_b.cy;
    if (dx * dx + dy * dy <= TARGET_RADIUS_PX * TARGET_RADIUS_PX) return 1;
    /* Forward approach optical flow: ball moves downward (+dy) near same column */
    if (dx >= -TARGET_RADIUS_PX && dx <= TARGET_RADIUS_PX &&
        dy > 0 && dy <= TARGET_APPROACH_DY_MAX) {
        return 1;
    }
    return 0;
}

static const Ball *match(const VisionFrame *f, Ball last) {
    int best = 0x7fffffff;
    const Ball *result = NULL;
    for (unsigned i = 0; i < f->count; ++i) {
        const Ball *b = &f->balls[i];
        if (!target_ball_continuous(last, *b)) continue;
        int dx = (int)b->cx - (int)last.cx;
        int dy = (int)b->cy - (int)last.cy;
        int d2 = dx * dx + dy * dy;
        if (d2 < best) {
            result = b;
            best = d2;
        }
    }
    return result;
}

void target_update(TargetManager *t, const VisionFrame *f) {
    if (!(f->status & 1)) {
        target_reset(t);
        return;
    }
    const Ball *selected = NULL;
    if (t->state == TARGET_LOCKED || t->state == TARGET_HOLD) {
        selected = match(f, t->last);
        if (!selected && ++t->misses < TARGET_MISS_LIMIT) {
            t->state = TARGET_HOLD;
            return;
        }
    }
    /* Initial acquisition or sustained loss: closest ball (highest cy) wins. */
    if (!selected) {
        for (unsigned i = 0; i < f->count; ++i) {
            const Ball *b = &f->balls[i];
            if (!selected || b->cy > selected->cy) selected = b;
        }
    }
    *t = (TargetManager){.state = TARGET_NONE};
    if (selected) {
        t->state = TARGET_LOCKED;
        t->last = *selected;
    }
}
