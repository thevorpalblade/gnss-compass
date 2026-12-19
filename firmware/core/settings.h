/* Persistent settings record: magic, version, length, payload, CRC-32. Pure encode/decode. */
#ifndef FW_SETTINGS_H
#define FW_SETTINGS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SETTINGS_MAGIC 0x31534347u   /* "GCS1" */
#define SETTINGS_VERSION 2   /* 2 added the antenna mount; a version 1 record still loads */

typedef struct {
    int8_t orient[9];          /* boat = M * board */
    float level_pitch, level_roll;
    float A[9], b[3], dip;     /* compass calibration */
    uint8_t cal_kind;          /* MC_NONE / MC_SWING / MC_TRUTH */
    uint32_t cal_gps_s;        /* when accepted */
    uint8_t mount_starboard;   /* the GNSS antennas: rover to starboard (1) or port (0) of the base */
    double mount_baseline_m;   /* antenna separation */
    double mount_offset_deg;   /* heading offset of the baseline from the keel */
} settings_t;

void settings_default(settings_t *s);
size_t settings_encode(const settings_t *s, uint8_t out[256]);
bool settings_decode(const uint8_t *in, size_t n, settings_t *s);
uint32_t settings_crc32(const uint8_t *d, size_t n);   /* the record's CRC-32 (for tests) */

#endif
