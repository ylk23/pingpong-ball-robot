#include "vision_rx.h"
#include <string.h>

static uint16_t le(const uint8_t *p) {
    return (uint16_t)(p[0] | ((unsigned)p[1] << 8));
}

static uint16_t crc16(const uint8_t *p, unsigned n) {
    uint16_t crc = 0xffff;
    while (n--) {
        crc ^= *p++;
        for (unsigned i = 0; i < 8; ++i)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xa001 : 0);
    }
    return crc;
}

int vision_valid(const VisionRx *r, uint32_t ms) {
    return r->valid && ms - r->last_ms < VISION_TIMEOUT_MS;
}

static void drop(VisionRx *r, unsigned n) {
    r->used -= n;
    memmove(r->buf, r->buf + n, r->used);
}

int vision_feed(VisionRx *r, uint8_t byte, uint32_t ms, VisionFrame *out) {
    uint8_t *b = r->buf;
    b[r->used++] = byte;
    /* Retain partial sync words on damage, even inside a failed packet. */
    while (r->used) {
        if (b[0] != 0xaa || (r->used >= 2 && b[1] != 0x55)) goto bad;
        if (r->used < 3) break;
        if (b[2] < 4 || b[2] > 54 || (b[2]-4)%5) goto bad;
        if (r->used < 7) break;
        unsigned n = b[6], size = b[2]+5;
        if (b[2] != 4+5*n) goto bad;
        if (r->used < size) break;
        if (crc16(b+2, size-4) != le(b+size-2)) goto bad;
        if (!(b[5]==1 || (b[5]==3 && n==10) ||
              ((b[5]==4 || b[5]==8) && !n))) goto bad;
        for (unsigned i=0; i<n; ++i) {
            const uint8_t *p=b+7+5*i;
            if (le(p)>=320 || le(p+2)>=240 || p[4]>2) goto bad;
        }
        uint16_t seq=le(b+3);
        if (r->have_seq && seq==r->last_seq) {
            drop(r,size);
            continue;
        }
        out->seq=seq;
        out->status=b[5];
        out->count=n;
        for (unsigned i=0; i<n; ++i) {
            const uint8_t *p=b+7+5*i;
            out->balls[i]=(Ball){le(p),le(p+2),p[4]};
        }
        r->have_seq=1;
        r->last_seq=seq;
        r->last_ms=ms;
        r->valid=b[5]&1;
        drop(r,size);
        return 1;
bad:
        drop(r,1);
    }
    return 0;
}

