#ifndef FW_NET_H
#define FW_NET_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool net_init(void);               /* WiFi chip + lwIP; false if the chip failed */
void net_poll(uint32_t now_ms);    /* join/rejoin with backoff, mDNS on link up */
bool net_up(void);
const char *net_ssid(void);        /* network in use (or being tried); never the password */
int net_rssi(void);                /* dBm, 0 if unknown */
void net_ip(char *out, size_t cap);
uint32_t net_down_ms(uint32_t now_ms);

#endif
