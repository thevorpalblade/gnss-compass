/* One TCP listen port. Up to SS_MAX_CLIENTS clients; with a ring, every client gets every byte from
 * its own cursor (starting live). Bytes received from any client go to on_rx. */
#ifndef FW_STREAM_SERVER_H
#define FW_STREAM_SERVER_H
#include <stdbool.h>
#include <stdint.h>

#include "ring.h"

#define SS_MAX_CLIENTS 3

typedef struct stream_server stream_server_t;
typedef void (*ss_rx_fn)(stream_server_t *s, int client, const uint8_t *d, uint16_t n, void *arg);

typedef struct {
    struct tcp_pcb *pcb;
    stream_server_t *srv;
    uint32_t cursor;
    int idx;
    bool used;
} ss_client_t;

struct stream_server {
    struct tcp_pcb *listen;
    ring_t *ring;      /* NULL: no fan-out (e.g. status port) */
    ss_rx_fn on_rx;
    void *arg;
    ss_client_t c[SS_MAX_CLIENTS];
    uint32_t dropped_clients, lost_bytes;
};

bool ss_start(stream_server_t *s, uint16_t port, ring_t *ring, ss_rx_fn on_rx, void *arg);
void ss_pump(stream_server_t *s);
bool ss_send(stream_server_t *s, int client, const char *text);
int ss_count(const stream_server_t *s);

#endif
