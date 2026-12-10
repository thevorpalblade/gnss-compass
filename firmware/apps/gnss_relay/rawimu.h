/* Raw IMU frames for TCP 2103: A5 5A, type, len, payload (little-endian), CRC-16/CCITT-FALSE. */
#ifndef FW_RAWIMU_H
#define FW_RAWIMU_H
#include <stddef.h>
#include <stdint.h>

#define RAW_INERTIAL 1
#define RAW_MAGNETIC 2
#define RAW_PRESSURE 3
#define RAW_TIME 4
#define RAW_CONFIG 5
#define RAW_FLAG_PICO_TIME 1
#define RAW_MAX_FRAME 96

uint16_t raw_crc16(const uint8_t *d, size_t n);
size_t raw_inertial(uint8_t *out, int64_t t, uint8_t flags, const int16_t g[3], const int16_t a[3]);
size_t raw_magnetic(uint8_t *out, int64_t t, uint8_t flags, const int16_t m[3]);
size_t raw_pressure(uint8_t *out, int64_t t, uint8_t flags, uint32_t p, int16_t temp);
size_t raw_time(uint8_t *out, int64_t t, uint8_t state, uint32_t pps, int32_t offset_us, int32_t drift_ppb,
                uint16_t jitter_us);
size_t raw_config(uint8_t *out, const float scales[3], const int8_t orient[9], float level_pitch, float level_roll,
                  const float A[9], const float b[3], float dip, uint8_t kind);

#endif
