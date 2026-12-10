from dataclasses import dataclass


@dataclass(frozen=True)
class Config:
    baseline_m: float = 0.893
    # masks
    elev_mask_deg: float = 15.0
    cn0_mask: float = 33.0
    # search
    grid_step_deg: float = 2.5
    max_tilt_deg: float = 45.0
    stack_k: int = 5
    stack_spread_deg: float = 10.0
    ratio_min: float = 1.3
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
    # mounting: None = report raw baseline azimuth/tilt (dataset convention)
    rover_side: str | None = None        # "port" | "starboard" | None
    heading_offset_deg: float = 0.0
