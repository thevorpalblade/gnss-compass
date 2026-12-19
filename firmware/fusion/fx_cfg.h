/* The solver's configuration: the fields of compass/config.py's Config that the C uses, with the same defaults
 * (fx_cfg_default). The grid (2.5 deg steps, 45 deg tilt) is fixed in fx_search.h. */
#ifndef FX_CFG_H
#define FX_CFG_H

enum { FX_MOUNT_RAW = 0, FX_MOUNT_PORT = 1, FX_MOUNT_STARBOARD = 2 };

typedef struct {
    double baseline_m;
    int stack_k;
    double stack_agree_ratio, ratio_min;
    double sigma_phase_cyc, sigma_len_m, len_tol_m, res_rms_max_cyc, max_tilt_deg;
    int min_dd, min_systems;
    int agree_n;
    double agree_deg;
    double res_slip_cyc, refix_res_max_cyc, gf_jump_m;
    int hold_min_sats;
    double hold_timeout_s;
    int xcheck_every;
    double xcheck_ratio, xcheck_deg;
    /* gyro aid: used only when the solver is given an aid with a usable prediction */
    double aid_window_deg, aid_window_tilt_deg, aid_window_sigmas, aid_screen_sigmas, aid_confirm_s;
    int rover_side;              /* FX_MOUNT_*: Config.rover_side None / "port" / "starboard" */
    double heading_offset_deg;
} fx_cfg_t;

void fx_cfg_default(fx_cfg_t *c);

#endif
