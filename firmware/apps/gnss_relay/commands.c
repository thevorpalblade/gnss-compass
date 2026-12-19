#include "commands.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool dir_vec(const char *s, int v[3]) {
    static const struct { const char *name; int v[3]; } dirs[] = {
        {"fwd", {1, 0, 0}}, {"aft", {-1, 0, 0}}, {"stbd", {0, 1, 0}},
        {"port", {0, -1, 0}}, {"down", {0, 0, 1}}, {"up", {0, 0, -1}}};
    for (unsigned i = 0; i < sizeof dirs / sizeof dirs[0]; i++)
        if (!strcmp(s, dirs[i].name)) {
            memcpy(v, dirs[i].v, sizeof dirs[i].v);
            return true;
        }
    return false;
}

static void cross(const int a[3], const int b[3], int o[3]) {
    o[0] = a[1] * b[2] - a[2] * b[1];
    o[1] = a[2] * b[0] - a[0] * b[2];
    o[2] = a[0] * b[1] - a[1] * b[0];
}

static bool parse_orient(const char *args, int8_t m[9]) {
    char a1, a2, d1[8], d2[8];
    if (sscanf(args, " %c=%7s %c=%7s", &a1, d1, &a2, d2) != 4) return false;
    int ax1 = a1 - 'x', ax2 = a2 - 'x';
    if (ax1 < 0 || ax1 > 2 || ax2 < 0 || ax2 > 2 || ax1 == ax2) return false;
    int col[3][3] = {{0}}, v[3];
    if (!dir_vec(d1, col[ax1]) || !dir_vec(d2, col[ax2])) return false;
    int third = 3 - ax1 - ax2;
    /* right-handed board axes: z = x * y, x = y * z, y = z * x */
    cross(col[(third + 1) % 3], col[(third + 2) % 3], v);
    if (!v[0] && !v[1] && !v[2]) return false;
    memcpy(col[third], v, sizeof v);
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) m[r * 3 + c] = (int8_t)col[c][r];
    return true;
}

cmd_t cmd_parse(const char *line) {
    cmd_t c;
    memset(&c, 0, sizeof c);
    if (!strcmp(line, "imu")) {
        c.kind = CMD_IMU;
    } else if (!strncmp(line, "truth ", 6)) {
        unsigned long tow;
        c.kind = sscanf(line + 6, "%lu %f %f %f", &tow, &c.heading_deg, &c.sigma_deg, &c.variation_deg) == 4
                     ? CMD_TRUTH : CMD_BAD;
        c.tow_ms = (uint32_t)tow;
    } else if (!strncmp(line, "orient ", 7)) {
        c.kind = parse_orient(line + 7, c.orient) ? CMD_ORIENT : CMD_BAD;
    } else if (!strcmp(line, "level")) {
        c.kind = CMD_LEVEL;
    } else if (!strcmp(line, "magcal swing")) {
        c.kind = CMD_MAGCAL_SWING;
    } else if (!strcmp(line, "magcal reset")) {
        c.kind = CMD_MAGCAL_RESET;
    } else if (!strncmp(line, "mount ", 6)) {
        char side[16];
        int used = 0;
        c.kind = CMD_BAD;
        /* mount starboard|port BASELINE_M OFFSET_DEG: a baseline from 0.1 to 10 m, an offset within +-180 deg */
        if (sscanf(line + 6, "%15s %lf %lf%n", side, &c.baseline_m, &c.offset_deg, &used) == 3 && !line[6 + used] &&
            (!strcmp(side, "starboard") || !strcmp(side, "port")) && c.baseline_m >= 0.1 && c.baseline_m <= 10.0 &&
            c.offset_deg >= -180.0 && c.offset_deg <= 180.0) {
            c.kind = CMD_MOUNT;
            c.starboard = !strcmp(side, "starboard");
        }
    } else if (!strncmp(line, "truth", 5) || !strncmp(line, "orient", 6) || !strncmp(line, "magcal", 6) ||
               !strncmp(line, "mount", 5)) {
        c.kind = CMD_BAD;
    } else {
        c.kind = CMD_NONE;
    }
    return c;
}

void orient_apply(const int8_t m[9], const float in[3], float out[3]) {
    for (int r = 0; r < 3; r++) out[r] = m[r * 3] * in[0] + m[r * 3 + 1] * in[1] + m[r * 3 + 2] * in[2];
}
