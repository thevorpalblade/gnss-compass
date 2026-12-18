/* Receiver health from the passing byte stream, and when to (re)enable raw output. Pure logic. */
#ifndef FW_RECEIVER_H
#define FW_RECEIVER_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RX_BOOT_DELAY_MS 2000u
#define RX_MSM_TIMEOUT_MS 5000u
#define RX_SILENT_MS 5000u
#define RX_REENABLE_MIN_MS 10000u
#define RX_CLIENT_IDLE_MS 1000u

typedef struct {
    uint8_t st;            /* frame scanner state */
    uint16_t len;          /* RTCM3 payload length */
    uint16_t skip;         /* bytes left to skip in the current frame */
    uint8_t t1;            /* first payload byte */
    bool any_byte, any_msm, enabled_once, client_midline;
    uint32_t last_byte_ms, last_msm_ms, last_enable_ms, enabled_at_ms, last_client_ms;
    uint32_t n_frames, n_enables;
    char line[96];         /* NMEA line being collected (text between RTCM frames) */
    uint8_t line_len;
    bool in_line;
    char rmc[96];          /* last complete $..RMC sentence */
    bool rmc_new;
    uint32_t rmc_ms;
} rx_t;

void rx_init(rx_t *r);
void rx_feed(rx_t *r, const uint8_t *d, uint32_t n, uint32_t now_ms);          /* receiver -> clients */
void rx_note_client(rx_t *r, const uint8_t *d, uint32_t n, uint32_t now_ms);   /* clients -> receiver */
bool rx_want_enable(const rx_t *r, uint32_t now_ms);
void rx_mark_enabled(rx_t *r, uint32_t now_ms);
bool rx_silent(const rx_t *r, uint32_t now_ms);
size_t nmea_command(char *out, size_t cap, const char *body);                  /* "$body*CS\r\n" */
int64_t rmc_gps_seconds(const char *rmc);
bool rmc_speed_mps(const char *rmc, double *mps);   /* speed over ground; false if invalid, no fix or no speed */   /* GPS s since 1980-01-06 (leap 18); -1 if invalid or no fix */

#endif
