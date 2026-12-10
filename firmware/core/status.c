#include "status.h"

#include <string.h>

#include "stream_server.h"
#include "sys.h"

static stream_server_t srv;
static status_fn app_fn;
static char line[SS_MAX_CLIENTS][80];
static uint8_t len[SS_MAX_CLIENTS];
static int pending;           /* 0 none, 1 bootsel, 2 reboot */
static uint32_t pending_at;
static bool pending_armed;

static void handle(int client, const char *cmd) {
    static char out[768];
    if (!strcmp(cmd, "bootsel")) {
        ss_send(&srv, client, "rebooting to USB bootloader\n");
        pending = 1;
    } else if (!strcmp(cmd, "reboot")) {
        ss_send(&srv, client, "rebooting\n");
        pending = 2;
    } else {
        out[0] = 0;
        app_fn(cmd, out, sizeof out);
        ss_send(&srv, client, out);
    }
}

static void on_rx(stream_server_t *s, int client, const uint8_t *d, uint16_t n, void *arg) {
    (void)s;
    (void)arg;
    for (uint16_t i = 0; i < n; i++) {
        char ch = (char)d[i];
        if (ch == '\r') continue;
        if (ch == '\n') {
            line[client][len[client]] = 0;
            if (len[client]) handle(client, line[client]);
            len[client] = 0;
        } else if (len[client] < sizeof line[0] - 1) {
            line[client][len[client]++] = ch;
        }
    }
}

void status_start(uint16_t port, status_fn fn) {
    app_fn = fn;
    ss_start(&srv, port, NULL, on_rx, NULL);
}

void status_poll(uint32_t now) {
    if (!pending) return;
    if (!pending_armed) {
        pending_armed = true;
        pending_at = now;
        return;
    }
    if (now - pending_at < 300) return;  /* let the reply go out */
    if (pending == 1) sys_bootsel();
    sys_reboot();
}
