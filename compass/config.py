from dataclasses import dataclass


@dataclass(frozen=True)
class Config:
    baseline_m: float = 0.893
    # masks
    elev_mask_deg: float = 10.0
    cn0_mask: float = 33.0
    # search
    grid_step_deg: float = 2.5
    max_tilt_deg: float = 45.0
    stack_k: int = 5
    stack_agree_ratio: float = 1.5       # stack while every epoch's rms at the stack's best is within this of its own
                                         # minimum (search.stack_agrees)
    ratio_min: float = 1.5
    # least squares / validation
    sigma_phase_cyc: float = 0.02
    sigma_len_m: float = 0.01
    len_tol_m: float = 0.03
    res_rms_max_cyc: float = 0.1
    min_dd: int = 6
    min_systems: int = 2
    # acquisition
    agree_n: int = 3
    agree_deg: float = 2.0
    # tracking
    res_slip_cyc: float = 0.25
    refix_res_max_cyc: float = 0.1
    gf_jump_m: float = 0.05
    hold_min_sats: int = 5
    hold_timeout_s: float = 30.0
    xcheck_every: int = 10
    xcheck_ratio: float = 2.0
    xcheck_deg: float = 5.0
    # gyro aid (compass.fusion.aid): used only when the solver is given an aid with a usable prediction
    aid_window_deg: float = 3.0          # half-width floor of the aided search window in azimuth: wrong integer
                                         # sets sit 4-5 deg from the truth on a 0.9 m baseline, and real fixes
                                         # stay within 2.6 deg of a usable prediction
    aid_window_tilt_deg: float = 6.0     # ... in tilt: GNSS tilt wanders (3 x the filter's 2 deg tilt floor)
    aid_window_sigmas: float = 3.0       # ... else this many prediction sigmas
    aid_screen_sigmas: float = 3.0       # double differences / carried integers off the prediction by more
                                         # than this many combined sigmas (floor res_slip_cyc) are refused
    aid_confirm_s: float = 60.0          # an aided fix the unaided search has not confirmed by then is dropped
    # mounting: None = report raw baseline azimuth/tilt (dataset convention)
    rover_side: str | None = None        # "port" | "starboard" | None
    heading_offset_deg: float = 0.0
