/* Single-producer byte ring with any number of consumers, each holding its own cursor.
 * head and cursors are free-running 32-bit byte counts; differences are taken modulo 2^32. */
#ifndef FW_RING_H
#define FW_RING_H
#include <stdint.h>

#define RING_GUARD 256u  /* bytes kept back from the producer while a consumer copies */

typedef struct {
    uint8_t *buf;
    uint32_t mask;
    volatile uint32_t head;  /* total bytes ever written */
} ring_t;

void ring_init(ring_t *r, uint8_t *mem, uint32_t size_pow2);

static inline void ring_put(ring_t *r, uint8_t b) {
    r->buf[r->head & r->mask] = b;
    __sync_synchronize();
    r->head = r->head + 1;
}

uint32_t ring_head(const ring_t *r);
uint32_t ring_avail(const ring_t *r, uint32_t cursor);
uint32_t ring_sync(const ring_t *r, uint32_t *cursor);  /* moves a lagging cursor; returns bytes lost */
uint32_t ring_peek(const ring_t *r, uint32_t cursor, uint8_t *out, uint32_t max);

#endif
