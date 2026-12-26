#include <stddef.h>
#include "target_manager.h"

void target_reset(TargetManager *t) {
    *t = (TargetManager){0};
}

static const Ball *match(const VisionFrame *f, Ball last) {
    int best = TARGET_RADIUS_PX * TARGET_RADIUS_PX + 1;
    const Ball *result = NULL;
    for (unsigned i = 0; i < f->count; ++i) {
        const Ball *b = &f->balls[i];
        if (b->color != last.color) continue;
        int dx = (int)b->cx - last.cx;
        int dy = (int)b->cy - last.cy;
        int d2 = dx*dx + dy*dy;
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
    /* Initial acquisition or sustained loss. First in frame wins ties. */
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
