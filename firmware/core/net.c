#include "net.h"

#include <stdio.h>

#include "lwip/apps/mdns.h"
#include "lwip/ip4_addr.h"
#include "pico/cyw43_arch.h"
#include "secrets.h"
#include "usb_cdc.h"

#ifndef FW_HOSTNAME
#define FW_HOSTNAME "gps-compass-node"
#endif
#define JOIN_TIMEOUT_MS 30000u
#define BACKOFF_MIN_MS 1000u
#define BACKOFF_MAX_MS 30000u

typedef struct {
    const char *ssid, *pass;
} wifi_net_t;
static const wifi_net_t NETS[] = WIFI_NETWORKS;
#define N_NETS ((int)(sizeof NETS / sizeof NETS[0]))
_Static_assert(N_NETS >= 1 && N_NETS <= 4, "WIFI_NETWORKS needs 1 to 4 entries");

static bool up, tried, mdns_added;
static int cur, last_good = -1, tried_in_pass;
static uint32_t attempt_ms, backoff_ms = BACKOFF_MIN_MS, down_since_ms;

static struct netif *sta(void) { return &cyw43_state.netif[CYW43_ITF_STA]; }

bool net_init(void) {
    if (cyw43_arch_init_with_country(WIFI_COUNTRY) != 0) return false;
    cyw43_arch_enable_sta_mode();
    return true;
}

void net_poll(uint32_t now) {
    int ls = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
    if (ls == CYW43_LINK_UP) {
        if (!up) {
            up = true;
            last_good = cur;
            backoff_ms = BACKOFF_MIN_MS;
            if (!mdns_added) {
                mdns_resp_init();
                mdns_resp_add_netif(sta(), FW_HOSTNAME);
                mdns_added = true;
            } else {
                mdns_resp_announce(sta());
            }
            char ip[20];
            net_ip(ip, sizeof ip);
            usb_log("wifi up on %s, ip %s, %s.local\n", NETS[cur].ssid, ip, FW_HOSTNAME);
        }
        return;
    }
    if (up) {
        up = false;
        down_since_ms = now;
        tried_in_pass = 0;
        usb_log("wifi down (status %d)\n", ls);
    }
    bool joining = tried && (ls == CYW43_LINK_JOIN || ls == CYW43_LINK_NOIP) && now - attempt_ms < JOIN_TIMEOUT_MS;
    if (joining) return;
    /* Move through the list without waiting; back off only after a full pass. */
    bool pass_done = tried_in_pass >= N_NETS;
    if (tried && pass_done && now - attempt_ms < backoff_ms) return;
    if (pass_done) {
        backoff_ms = backoff_ms * 2 > BACKOFF_MAX_MS ? BACKOFF_MAX_MS : backoff_ms * 2;
        tried_in_pass = 0;
    }
    if (tried_in_pass == 0) {
        cur = last_good >= 0 ? last_good : 0;
    } else {
        cur = (cur + 1) % N_NETS;
    }
    if (tried) {  /* abandon the previous join before starting the next one */
        cyw43_arch_disable_sta_mode();
        cyw43_arch_enable_sta_mode();
    }
    tried = true;
    tried_in_pass++;
    attempt_ms = now;
    usb_log("wifi joining %s (last status %d)\n", NETS[cur].ssid, ls);
    cyw43_arch_wifi_connect_async(NETS[cur].ssid, NETS[cur].pass, CYW43_AUTH_WPA2_MIXED_PSK);
}

const char *net_ssid(void) { return NETS[cur].ssid; }

bool net_up(void) { return up; }

int net_rssi(void) {
    int32_t rssi = 0;
    if (!up || cyw43_wifi_get_rssi(&cyw43_state, &rssi) != 0) return 0;
    return (int)rssi;
}

void net_ip(char *out, size_t cap) { snprintf(out, cap, "%s", ip4addr_ntoa(netif_ip4_addr(sta()))); }

uint32_t net_down_ms(uint32_t now) { return up ? 0 : now - down_since_ms; }
