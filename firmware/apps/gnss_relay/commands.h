/* Status-port commands for the IMU. Pure parsing. */
#ifndef FW_COMMANDS_H
#define FW_COMMANDS_H
#include <stdint.h>

typedef enum { CMD_NONE, CMD_IMU, CMD_TRUTH, CMD_ORIENT, CMD_LEVEL, CMD_MAGCAL_SWING, CMD_MAGCAL_RESET, CMD_MOUNT,
               CMD_BAD } cmd_kind_t;

typedef struct {
    cmd_kind_t kind;
    uint32_t tow_ms;
    float heading_deg, sigma_deg, variation_deg;
    int8_t orient[9];      /* boat = M * board, row-major */
    uint8_t starboard;     /* CMD_MOUNT: the rover's side, the antenna separation, the heading offset */
    double baseline_m, offset_deg;
} cmd_t;

cmd_t cmd_parse(const char *line);
void orient_apply(const int8_t m[9], const float in[3], float out[3]);

#endif
