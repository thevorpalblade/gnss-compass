#include "ring.h"

void ring_init(ring_t *r, uint8_t *mem, uint32_t size_pow2) {
    r->buf = mem;
    r->mask = size_pow2 - 1;
    r->head = 0;
}

uint32_t ring_head(const ring_t *r) { return r->head; }

uint32_t ring_avail(const ring_t *r, uint32_t cursor) { return r->head - cursor; }

uint32_t ring_sync(const ring_t *r, uint32_t *cursor) {
    uint32_t cap = r->mask + 1 - RING_GUARD;
    uint32_t avail = r->head - *cursor;
    if (avail <= cap) return 0;
    uint32_t lost = avail - cap;
    *cursor += lost;
    return lost;
}

uint32_t ring_peek(const ring_t *r, uint32_t cursor, uint8_t *out, uint32_t max) {
    uint32_t n = r->head - cursor;
    if (n > max) n = max;
    for (uint32_t i = 0; i < n; i++) out[i] = r->buf[(cursor + i) & r->mask];
    return n;
}
