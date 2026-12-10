#include "stream_server.h"

#include <string.h>

#include "lwip/tcp.h"

static err_t close_client(ss_client_t *c) {
    err_t e = ERR_OK;
    if (c->pcb) {
        tcp_arg(c->pcb, NULL);
        tcp_recv(c->pcb, NULL);
        tcp_err(c->pcb, NULL);
        if (tcp_close(c->pcb) != ERR_OK) {
            tcp_abort(c->pcb);
            e = ERR_ABRT;
        }
    }
    c->pcb = NULL;
    c->used = false;
    return e;
}

static err_t on_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    ss_client_t *c = arg;
    (void)err;
    if (!c) {
        if (p) pbuf_free(p);
        return ERR_OK;
    }
    if (!p) return close_client(c);
    for (struct pbuf *q = p; q; q = q->next)
        if (c->srv->on_rx) c->srv->on_rx(c->srv, c->idx, q->payload, q->len, c->srv->arg);
    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
}

static void on_err(void *arg, err_t err) {
    ss_client_t *c = arg;
    (void)err;
    if (c) {  /* lwIP has already freed the pcb */
        c->pcb = NULL;
        c->used = false;
    }
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
    stream_server_t *s = arg;
    if (err != ERR_OK || !pcb) return ERR_VAL;
    int i = 0;
    while (i < SS_MAX_CLIENTS && s->c[i].used) i++;
    if (i == SS_MAX_CLIENTS) {
        tcp_abort(pcb);
        return ERR_ABRT;
    }
    ss_client_t *c = &s->c[i];
    c->pcb = pcb;
    c->srv = s;
    c->idx = i;
    c->used = true;
    c->cursor = s->ring ? ring_head(s->ring) : 0;
    tcp_arg(pcb, c);
    tcp_recv(pcb, on_recv);
    tcp_err(pcb, on_err);
    tcp_nagle_disable(pcb);
    ip_set_option(pcb, SOF_KEEPALIVE);
    pcb->keep_idle = 10000;
    pcb->keep_intvl = 5000;
    pcb->keep_cnt = 3;
    return ERR_OK;
}

bool ss_start(stream_server_t *s, uint16_t port, ring_t *ring, ss_rx_fn on_rx, void *arg) {
    memset(s, 0, sizeof *s);
    s->ring = ring;
    s->on_rx = on_rx;
    s->arg = arg;
    struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
    if (!pcb) return false;
    if (tcp_bind(pcb, IP_ANY_TYPE, port) != ERR_OK) {
        tcp_abort(pcb);
        return false;
    }
    s->listen = tcp_listen_with_backlog(pcb, SS_MAX_CLIENTS);
    if (!s->listen) return false;
    tcp_arg(s->listen, s);
    tcp_accept(s->listen, on_accept);
    return true;
}

void ss_pump(stream_server_t *s) {
    if (!s->ring) return;
    static uint8_t tmp[1024];
    for (int i = 0; i < SS_MAX_CLIENTS; i++) {
        ss_client_t *c = &s->c[i];
        if (!c->used || !c->pcb) continue;
        uint32_t lost = ring_sync(s->ring, &c->cursor);
        if (lost) {  /* more than a ring behind: this client is stuck */
            s->lost_bytes += lost;
            s->dropped_clients++;
            close_client(c);
            continue;
        }
        uint32_t room = tcp_sndbuf(c->pcb);
        if (room > sizeof tmp) room = sizeof tmp;
        uint32_t n = ring_peek(s->ring, c->cursor, tmp, room);
        if (!n) continue;
        if (tcp_write(c->pcb, tmp, (u16_t)n, TCP_WRITE_FLAG_COPY) == ERR_OK) {
            c->cursor += n;
            tcp_output(c->pcb);
        }
    }
}

bool ss_send(stream_server_t *s, int client, const char *text) {
    ss_client_t *c = &s->c[client];
    if (!c->used || !c->pcb) return false;
    size_t n = strlen(text);
    if (n > tcp_sndbuf(c->pcb)) n = tcp_sndbuf(c->pcb);
    if (tcp_write(c->pcb, text, (u16_t)n, TCP_WRITE_FLAG_COPY) != ERR_OK) return false;
    tcp_output(c->pcb);
    return true;
}

int ss_count(const stream_server_t *s) {
    int n = 0;
    for (int i = 0; i < SS_MAX_CLIENTS; i++) n += s->c[i].used;
    return n;
}
