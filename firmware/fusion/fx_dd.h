/* compass.epochs.DDSet in C: one row per within-system double difference (sat - ref) on one frequency. */
#ifndef FX_DD_H
#define FX_DD_H

#include <stdint.h>

#include "fx_search.h"

#define FX_L5_HZ 1176.45e6

typedef struct {
    char sys;                    /* 'G', 'E', 'C' */
    uint8_t prn;                 /* "G06" = {'G', 6} */
} fx_sat_t;

typedef struct {
    int32_t tow_ms;
    int n;
    fx_sat_t sat[FXS_MAXDD], ref[FXS_MAXDD];
    double freq[FXS_MAXDD], lam[FXS_MAXDD], u[FXS_MAXDD][3], phi[FXS_MAXDD], el[FXS_MAXDD];
    uint8_t slip[FXS_MAXDD];
} fxd_t;

#endif
