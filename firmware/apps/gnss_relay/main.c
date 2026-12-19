/* gnss_relay: two LC29H receivers <-> TCP 2101/2102 (3 clients each) + USB CDC 1/2; status on 2100. */
#include <stdio.h>
#include <string.h>

#include "compass_core.h"
#include "config.h"
#include "imu_app.h"
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "net.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"
#include "receiver.h"
#include "ring.h"
#include "skdelta.h"
#include "status.h"
#include "stream_server.h"
#include "sys.h"
#include "usb_cdc.h"

#define N_RX 2
static const char *const NAME[N_RX] = {"base", "rover"};
static uart_inst_t *const UART[N_RX] = {uart0, uart1};
static const uint TX_PIN[N_RX] = {BASE_TX_PIN, ROVER_TX_PIN};
static const uint RX_PIN[N_RX] = {BASE_RX_PIN, ROVER_RX_PIN};
static const uint16_t TCP_PORT[N_RX] = {BASE_TCP_PORT, ROVER_TCP_PORT};

static uint8_t mem[N_RX][RING_SIZE];
static ring_t ring[N_RX];
static rx_t rx[N_RX];
static stream_server_t srv[N_RX];
static uint32_t scan_cur[N_RX], usb_cur[N_RX], usb_lost[N_RX];
static bool wifi_chip;
static stream_server_t srv_raw, srv_sk;

static void uart0_irq(void) {
    while (uart_is_readable(uart0)) ring_put(&ring[0], (uint8_t)uart_getc(uart0));
}
static void uart1_irq(void) {
    while (uart_is_readable(uart1)) ring_put(&ring[1], (uint8_t)uart_getc(uart1));
}

static void uart_setup(int i, irq_handler_t handler, uint irq) {
    uart_init(UART[i], RECEIVER_BAUD);
    gpio_set_function(TX_PIN[i], UART_FUNCSEL_NUM(UART[i], TX_PIN[i]));
    gpio_set_function(RX_PIN[i], UART_FUNCSEL_NUM(UART[i], RX_PIN[i]));
    uart_set_fifo_enabled(UART[i], true);
    irq_set_exclusive_handler(irq, handler);
    irq_set_enabled(irq, true);
    uart_set_irq_enables(UART[i], true, false);
}

static void to_receiver(int i, const uint8_t *d, uint32_t n) {
    uart_write_blocking(UART[i], d, n);
    rx_note_client(&rx[i], d, n, sys_now_ms());
}

static void on_client_rx(stream_server_t *s, int client, const uint8_t *d, uint16_t n, void *arg) {
    (void)s;
    (void)client;
    to_receiver((int)(intptr_t)arg, d, n);
}

static void enable_raw(int i, uint32_t now) {
    char cmd[32];
    size_t n = nmea_command(cmd, sizeof cmd, "PAIR432,1");
    uart_write_blocking(UART[i], (const uint8_t *)cmd, n);
    n = nmea_command(cmd, sizeof cmd, "PAIR436,1");
    uart_write_blocking(UART[i], (const uint8_t *)cmd, n);
    rx_mark_enabled(&rx[i], now);
    usb_log("%s: raw output enabled (%lu)\n", NAME[i], (unsigned long)rx[i].n_enables);
}

static void tenths(char *out, size_t cap, uint32_t ms) {
    snprintf(out, cap, "%lu.%lu", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000 / 100));
}

static void status_cmd(const char *line, char *out, size_t cap) {
    if (imu_app_command(line, out, cap)) return;
    if (strcmp(line, "compass") == 0) {
        cc_status(out, cap);
        return;
    }
    if (strcmp(line, "status") != 0) {
        snprintf(out, cap, "commands: status compass imu truth orient level magcal bootsel reboot\n");
        return;
    }
    uint32_t now = sys_now_ms();
    char ip[20] = "-";
    if (wifi_chip) net_ip(ip, sizeof ip);
    size_t n = (size_t)snprintf(out, cap, "uptime %lu s  reset watchdog=%s  wifi %s ssid %s rssi %d dBm  ip %s\n",
                                (unsigned long)(now / 1000), sys_watchdog_reset() ? "yes" : "no",
                                net_up() ? "up" : "down", wifi_chip ? net_ssid() : "-", net_rssi(), ip);
    for (int i = 0; i < N_RX && n < cap; i++) {
        char msm[16] = "never", en[16] = "never";
        if (rx[i].any_msm) tenths(msm, sizeof msm, now - rx[i].last_msm_ms);
        if (rx[i].enabled_once) tenths(en, sizeof en, rx[i].enabled_at_ms);
        n += (size_t)snprintf(out + n, cap - n,
                              "%-5s bytes_in %lu  last_msm %s s  clients %d  usb %s  dropped %lu  "
                              "enables %lu  enabled_at %s s%s\n",
                              NAME[i], (unsigned long)ring_head(&ring[i]), msm, ss_count(&srv[i]),
                              usb_connected((uint8_t)(i + 1)) ? "yes" : "no",
                              (unsigned long)(srv[i].dropped_clients + usb_lost[i]),
                              (unsigned long)rx[i].n_enables, en, rx_silent(&rx[i], now) ? "  SILENT" : "");
    }
}

int main(void) {
    sys_init(WATCHDOG_MS);
    usb_init();
    ring_init(&ring[0], mem[0], RING_SIZE);
    ring_init(&ring[1], mem[1], RING_SIZE);
    rx_init(&rx[0]);
    rx_init(&rx[1]);
    uart_setup(0, uart0_irq, UART0_IRQ);
    uart_setup(1, uart1_irq, UART1_IRQ);
    imu_app_init();
    fxn_mount_t mount;
    bool stbd;
    imu_app_mount(&stbd, &mount.baseline_m, &mount.heading_offset_deg);
    mount.starboard = stbd;
    cc_start(&ring[0], &ring[1], &mount);

    wifi_chip = net_init();
    if (wifi_chip) {
        for (int i = 0; i < N_RX; i++) ss_start(&srv[i], TCP_PORT[i], &ring[i], on_client_rx, (void *)(intptr_t)i);
        status_start(STATUS_TCP_PORT, status_cmd);
        if (!ss_start(&srv_raw, IMU_TCP_PORT, imu_app_ring_raw(), NULL, NULL)) usb_log("port %d: listen failed\n", IMU_TCP_PORT);
        if (!ss_start(&srv_sk, SK_TCP_PORT, imu_app_ring_sk(), NULL, NULL)) usb_log("port %d: listen failed\n", SK_TCP_PORT);
    }

    static uint8_t tmp[512];
    uint32_t last_data_ms = 0, next_cc_log_ms = 10000;
    for (;;) {
        uint32_t now = sys_now_ms();
        sys_feed();
        cc_watch(now);
        usb_task();
        if (wifi_chip) {
            cyw43_arch_poll();
            net_poll(now);
        }
        for (int i = 0; i < N_RX; i++) {
            /* health scan over the new bytes */
            ring_sync(&ring[i], &scan_cur[i]);
            uint32_t n;
            while ((n = ring_peek(&ring[i], scan_cur[i], tmp, sizeof tmp)) > 0) {
                uint32_t before = rx[i].last_msm_ms;
                rx_feed(&rx[i], tmp, n, now);
                if (rx[i].last_msm_ms != before) last_data_ms = now;
                scan_cur[i] += n;
            }
            if (rx_want_enable(&rx[i], now)) enable_raw(i, now);
            if (wifi_chip) ss_pump(&srv[i]);

            /* USB CDC i+1: one more consumer, never blocks */
            uint8_t itf = (uint8_t)(i + 1);
            if (usb_connected(itf)) {
                usb_lost[i] += ring_sync(&ring[i], &usb_cur[i]);
                uint32_t room = usb_write_avail(itf);
                if (room > sizeof tmp) room = sizeof tmp;
                n = ring_peek(&ring[i], usb_cur[i], tmp, room);
                if (n) {
                    usb_cur[i] += usb_write(itf, tmp, n);
                    usb_flush(itf);
                }
                n = usb_read(itf, tmp, sizeof tmp);
                if (n) to_receiver(i, tmp, n);
            } else {
                usb_cur[i] = ring_head(&ring[i]);
            }
        }
        if (rx[0].rmc_new) {
            rx[0].rmc_new = false;
            imu_app_on_rmc(rx[0].rmc, time_us_64());
            double sog;
            if (rmc_speed_mps(rx[0].rmc, &sog)) cc_speed(sog);
        }
        /* the heading from core 1, as SignalK on the IMU's port */
        fxn_out_t res;
        while (cc_pop(&res)) {
            if (res.kind != FXN_HEADING) continue;
            char sk[160];
            size_t len = sk_heading_true(sk, sizeof sk, res.heading_deg);
            ring_t *skr = imu_app_ring_sk();
            for (size_t k = 0; k < len; k++) ring_put(skr, (uint8_t)sk[k]);
        }
        imu_app_poll(time_us_64());
        if ((int32_t)(now - next_cc_log_ms) >= 0) {          /* the compass status on the USB log, once a minute */
            next_cc_log_ms = now + 60000;
            static char line[640];
            cc_status(line, sizeof line);
            for (char *p = line, *nl; *p; p = nl + 1) {         /* usb_log holds 160 bytes: a line at a time */
                nl = strchr(p, '\n');
                if (!nl) break;
                usb_log("%.*s\n", (int)(nl - p), p);
            }
        }
        if (wifi_chip) {
            ss_pump(&srv_raw);
            ss_pump(&srv_sk);
        }
        if (wifi_chip) {
            status_poll(now);
            if (!net_up() && net_down_ms(now) > WIFI_REBOOT_MS) {
                usb_log("wifi down > %lu ms: rebooting\n", (unsigned long)WIFI_REBOOT_MS);
                sys_reboot();
            }
            int clients = ss_count(&srv[0]) + ss_count(&srv[1]);
            sys_led(!net_up() ? LED_NO_WIFI : clients ? LED_STREAMING : LED_WIFI_IDLE, now, last_data_ms);
        }
    }
}
