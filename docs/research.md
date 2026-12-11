# State of the art: GNSS heading from two antennas (research notes, 2026-12-10)

These notes are mostly from abstracts and summaries, not full papers, so treat the accuracy
figures as indicative.

## Is it still RTKLIB?

- For **general open-source RTK**, yes. Ready-made dual-antenna software is still mostly RTKLIB-based:
  the ROS wrappers [rtkrcv_ros, the Fraunhofer `gnss` package and ETH's `rtklibros`](https://journals.sagepub.com/doi/10.1177/1729881420904526)
  all run its moving-baseline mode. No 2025–26 open-source library was found that replaces it for heading.
- RTKLIB's moving-baseline mode is ordinary RTK with a baseline-length pseudo-measurement added on top.
  `constbl()` skips that measurement while the float solution is still uncertain, which is when
  it would help (see `findings.md`).

## Academic state of the art: the constrained LAMBDA family (Teunissen et al., Curtin)

- The known baseline length is what makes single-frequency, single-epoch attitude solvable,
  and it goes **into the ambiguity search itself**.
- Origins: [Park & Teunissen 2003](https://gnss.curtin.edu.au/wp-content/uploads/sites/21/2016/04/Park2003new.pdf),
  aimed at low-cost off-the-shelf receivers, and the
  [theory paper](https://gnss.curtin.edu.au/wp-content/uploads/sites/21/2016/04/Teunissen2008GNSSa.pdf).
- [C-LAMBDA](https://www.researchgate.net/publication/225472903_A_constrained_LAMBDA_method_for_GPS_attitude_determination)
  handles a single baseline; MC-LAMBDA handles several antennas for full 3-D attitude.
- Recent variants:
  - [constrained wrapped least squares](https://arxiv.org/pdf/2112.14813)
  - [Monte Carlo sampling](https://arxiv.org/pdf/1701.01792)
  - [baseline-length pseudo-observations in a Kalman filter with GPS and BeiDou (IEEE 2024)](https://ieeexplore.ieee.org/document/10462220/)
  - [low-cost dual-antenna in complex environments (2024)](https://doi.org/10.3390/rs16214026). It adds explicit cycle-slip
    detection and notes that plain LAMBDA struggles under obstruction.
  - [baseline-length-constrained heading and pitch (2024)](https://www.sciencedirect.com/science/article/abs/pii/S0263224124013770)
- Code is scarce. No maintained Python C-LAMBDA implementation for heading from raw observations was found;
  thesis code exists, e.g. [Politecnico di Milano 2022](https://www.politesi.polimi.it/retrieve/360e428a-0031-4678-b18f-6a328976ff1d/2022_04_HerreroRodrigo.pdf).

## Our method, the Ambiguity Function Method (AFM), is well established

- It dates from Counselman and Gourevitch around 1981. The core idea is in [Counselman's patent](https://patents.google.com/patent/US4667203): search trial
  baseline vectors for the one that maximises the ambiguity function. Remondi then developed it for surveying
  ([1984, cited in his 1990 NOAA memo](https://repository.library.noaa.gov/view/noaa/52064/noaa_52064_DS1.pdf)).
  For a comparison with the fast ambiguity resolution approach and least-squares search, see [Erickson's Calgary thesis](https://www.ucalgary.ca/engo_webdocs/GL/92.20044.CErickson.pdf).
- LAMBDA replaced it for general RTK, where a 3-D search is expensive and noise-sensitive. With a **known baseline
  length** the search shrinks to a sphere, so AFM is cheap. Recent compass and attitude work uses exactly this:
  - [a rotation-matrix method based on the ambiguity function](https://www.researchgate.net/publication/303871654_Rotation_Matrix_Method_Based_on_Ambiguity_Function_for_GNSS_Attitude_Determination)
  - [low-cost single-frequency single-epoch (2021)](https://doi.org/10.3390/rs13142746), which puts the baseline length into the ambiguity-function objective
  - [an ION paper](https://www.ion.org/publications/abstract.cfm?articleID=15325): a two-angle search on the sphere for ultra-short urban baselines.
    This is essentially `tools/afm.py`.
- Our addition is **averaging the AF surfaces over 30 s windows**, which relies on a static rod. It is what makes the method hold up
  with these slip-prone receivers.

## Commercial and hardware reference points

- Receivers that solve it on the chip: u-blox F9P (moving base), Unicore UM982 (single board with two antenna inputs, used in e.g.
  [PPBv2](https://arxiv.org/pdf/2609.28933)), Quectel LC29H(EA) (moving base).
- [VectorNav](https://www.vectornav.com/solutions/gnss-compassing) claims 0.30–0.60° RMS at more than 0.5 m, **0.15–0.3° at 1 m** and 0.08–0.15° at 2 m.
  These are vendor figures. Ours is currently a 2° standard deviation over 30 s windows.

## Implication for this project: the hybrid pipeline

1. **Initialise** the integer ambiguities with a baseline-constrained search: AFM (we have it) or C-LAMBDA.
2. **Track**: hold those integers fixed in a Kalman filter, with per-satellite cycle-slip detection and re-initialisation
   of only the satellites that slipped. Target: a heading every epoch at 0.2–0.5°, also while moving.
3. Keep AFM as an **integrity check**. It correctly declined on every indoor hard case.

## Reading notes (full texts read 2026-12-10)

### Teunissen, "GNSS Ambiguity Resolution for Attitude Determination: Theory and Method" ([PDF](https://gnss.curtin.edu.au/wp-content/uploads/sites/21/2016/04/Teunissen2008GNSSa.pdf))
- Weighted-constraint compass model: minimise `||y - Aa - Bb||²_Qyy + σl⁻² (l - ||b||)²`. As σl → ∞ it becomes plain LAMBDA; as σl → 0 it becomes the hard length constraint.
- The integer objective is `F(a) = ||â - a||²_Qââ + G(a)`, where `G(a)` is the distance from the conditional baseline `b̂(a)` to the sphere of radius `l`.
- Cheap bounds replace `Q_b̂(a)` with `I/λ`, giving `min_b H = λ/(1+σl²λ) · (l - ||b̂(a)||)²`. `F1` uses λmin and `F2` uses λmax. Search-and-shrink on `F2`, then enumerate `F1 ≤ F1(ǎ2)`. In practice the final set often holds a single candidate.
- Three classes:
  - I: multi-frequency, where plain LAMBDA is enough.
  - II: long baselines, where LAMBDA on a quadratic approximation works.
  - III: short baselines with single-frequency, single-epoch data, which need the full C-LAMBDA.
- **Table 2:** single-frequency, single-epoch, 6 satellites, 1 m baseline, σp 30 cm gives only **8.5 %** success. All of these methods are seeded by the float solution, so they depend on code quality. Our double-difference code noise is 2–4 m, far worse than 30 cm.

### Li, Cui, Zhao, Lu, ION GNSS+ 2017, "Single-Epoch AR for Urban Ultra-Short Baseline Attitude…" ([abstract](https://www.ion.org/publications/abstract.cfm?articleID=15325); full text paywalled, $35, not bought)
- Explicitly **drops pseudorange and the float solution**. The known length shrinks the search to a sphere; a 2-D angle traversal yields candidate points; the objective uses only carrier phase and geometry, plus an acceptance test.
- This is the same idea as `tools/afm.py`, and it is the published answer to exactly our problem: low-cost receivers with poor code and multipath.

### Wang et al. 2021, *Remote Sensing* 13:2746 ([open access](https://www.mdpi.com/2072-4292/13/14/2746))
- u-blox M8T, patch antennas, 0.3–2 m baselines, single frequency and single epoch. Plain LAMBDA is "not recommended". C-LAMBDA still produces many **wrong fixes**, especially with one system and under trees.
- **The ratio test is invalid for C-LAMBDA**, so validate by geometry: **baseline length within 3 cm**, plus pitch and roll limits.
- Best result: 0.07° heading at 2 m.

### Xu et al. 2024, *Remote Sensing* 16:4026 ([open access](https://doi.org/10.3390/rs16214026))
- Hardware: a roughly USD 70 dual-frequency receiver, about 1.1 m baseline, length σ 2 cm.
- Masks: elevation ≥ 15° and SNR ≥ 30 dB-Hz.
- Slip detection uses LLI, the geometry-free combination and TDCP. A fix counts as correct if the length is within 3 cm.
- **Open sky:** 100 % fixed, heading **0.1°**, pitch 0.4°. Urban: 0.36° heading. Under heavy obstruction, plain LAMBDA and single-epoch C-LAMBDA nearly never fix.
- **Key idea, "C-Dynamics":** seed each epoch's initial baseline from the *previous* epoch's heading and pitch plus the known length (`b0 = R·l·[cos θ sin ψ, cos θ cos ψ, sin θ]`) instead of the single-point position. This raised the fix rate from 52.6 % to 84.4 %. Good initial coordinates matter more than the search method.

### Yang et al. 2024, IEEE TIM 73:1003414 ([IEEE](https://ieeexplore.ieee.org/document/10462220/); read via institutional access, local copy in `papers/`)
- Model: double-differenced phase plus code in a Kalman filter, **single-epoch mode**, MLAMBDA, ratio test threshold 3. Slips are detected with LLI, the geometry-free combination, Melbourne–Wübbena and the previous ambiguities.
- **The length constraint is one extra linearised row in `H`:** `s ≈ (b0/s0)·b`, with `σ` added to `R`. The linearisation point `b0` is **the previous successfully fixed epoch**.
  This is the same mechanism as RTKLIB's moving-baseline constraint, which the paper itself mentions. The difference is that RTKLIB linearises about the current float and drops the constraint while the float is uncertain.
- Hardware is geodetic (Trimble NetR9, choke-ring-class antennas) on 7.99 m (static) and 1.23 m (vehicle) baselines.
  With a 10° mask the constraint makes no difference (96 % fixed, 0.02° yaw). It helps only when satellites are scarce: at a 40° mask, the GPS-only fix rate goes from 59.7 % to 84.4 % and yaw RMS from 2.3° to 0.8°.
- **What this means for us:** the length constraint is a cheap add-on once a fix exists, linearised about the last *fixed* baseline. It does not rescue a filter whose float solution depends on code measurements as poor as ours, which is consistent with what RTKLIB did on our data.
### Li, Cui, Zhao, Lu 2018, *Sensors* 18:2114 ([open access](https://www.mdpi.com/1424-8220/18/7/2114)): the journal version of the ION 2017 paper
- **This is our method, published.** It is code-free and float-free: a sphere of known radius, a 2-D (pitch, heading) grid, and for each candidate the residual `v = rem(u_dd·b/λ − frac(φ_dd))` per double difference. Each residual is weighted by `||e^j − e^i||` (eqs. 15–19), and the score is the mean-square residual (MSR). Ambiguities then come straight from `round(u_dd·b/λ − frac(φ_dd))` (eq. 20), and the precise baseline is recomputed from them.
- **Grid steps:** `Δθ < 0.25λ/l` and `Δφ < 0.25λ/(l cos θ)` (eqs. 24, 27). For l = 0.893 m on L1 that means **steps under 3.0°**.
- **Acceptance test:** the ratio of the 2nd-best *valley* to the best valley, `MSR2/MSR1 ≥ 1.3`, counting valleys rather than neighbouring grid points. Add `| ||b|| − l | < thres_l` and a pitch check. They report about 90 % correct decisions.
- Results: low-cost receivers, 0.267 m baseline, **0.42° heading and 0.68° pitch** single-epoch. Fewer than 5–6 satellites, or all of them in one part of the sky, gives multiple valid intersections (their Fig. 4). The success rate falls quickly once phase noise exceeds about 0.05 cycles at 0.8 m (Fig. 5).

### Zhao et al. 2022, *Micromachines* 13:64 ([open access](https://www.mdpi.com/2072-666X/13/1/64)): baseline-constrained AFM (BCAFM)
- Uses AFM on a sphere or ring of known radius to replace RTK float or wrong fixes. Search time is under 0.5 s per epoch.
- Changes the ambiguity-function formula to suppress false peaks. Reports 0.54° heading at 0.3–0.42 m baselines, and 3.8 mm RMS length residual.

### Gong et al. 2015, *Sensors* 15:30093 (baseline *vector* constraint, file `papers/gong2015.pdf`)
- C-LAMBDA extended with prior heading and pitch from other sensors, using a growing ellipsoidal search. This only helps when an external attitude prior exists; for us that would be the previous epoch.

### Ding et al. 2021, *Remote Sensing* 13:3642 (single-antenna TDCP)
- Heading from a *moving* single antenna using time-differenced carrier phase. This doesn't apply to a static compass. Useful only for its Doppler-aided slip detection.

### Not obtained
- *Measurement* 2024 (S0263224124013770) and the ION 2017 full text (Li 2018 covers the ION work).

## Design conclusions for this project

1. **Keep a code-free, sphere-search initialiser (AFM).** Adopt Li 2018's details: grid step under 3° (`0.25λ/l`), weights `||e^j−e^i||`, and a valley-to-valley ratio of at least 1.3 instead of our ad-hoc 0.05 lead. The literature confirms that float-seeded methods (LAMBDA, C-LAMBDA, RTKLIB) fail when code is as poor as ours, and the ION 2017 paper takes the same code-free route.
2. **Then fix integers directly from the AFM baseline.** With `b` known to about 1–2 cm, `N = round(φ_dd − u·b/λ)` is unambiguous. This works best on the L1–L5 wide-lane (λ ≈ 0.75 m) first, then on L1 (0.19 m).
3. **Track with a phase-only Kalman filter** using the fixed integers and the length as a pseudo-observation (Yang 2024). Seed each epoch from the previous attitude (Xu 2024, C-Dynamics).
4. **Detect slips per satellite** (LLI, geometry-free L1−L5, TDCP), and re-fix only the satellite that slipped by rounding against the current baseline.
5. **Validate by geometry, not by ratio:** length within 3 cm (Wang 2021, Xu 2024), plus a pitch limit.
6. Use the masks the papers use: **elevation ≥ 15°, SNR ≥ 30 dB-Hz**, about what we found empirically (33 dB-Hz).
7. Target: about **0.1–0.2° heading at 0.893 m under open sky** (Xu 2024 got 0.1° at 1.1 m with similar-class hardware).

## Gyro / GNSS-attitude fusion (read 2026-12-11, for sub-project 5)

Local copies in `papers/` (gitignored) unless noted.

### Gao et al. 2021, Remote Sens. 13(14):2710 ([MDPI](https://www.mdpi.com/2072-4292/13/14/2710)): tightly coupled
- One EKF, state `[φ (misalignment), b_g (gyro bias, 1st-order Gauss-Markov), DD ambiguities]`; single-epoch
  ambiguities (infinite process noise). DD code + phase as measurements; MEMS-predicted attitude is the
  linearisation point, giving much better float solutions; MLAMBDA search.
- **MAQC** (the smaller step: most of the gain is from TC, yaw 3.17 → 0.32; MAQC takes it to 0.20): predict each DD range from the MEMS attitude; reject DDs whose residual exceeds
  `3·sqrt(σ²_obs + σ²_mems)` before the search; if the ratio test fails, drop the largest fixed residual and
  retry (about 3 times). It needs a time limit after an outage, because the covariance stops matching reality.
- Hardware: **two baselines (three antennas)**, 1.12 m and 0.99 m, Mosaic-X5 at 1 Hz, GPS L1 + BDS B1, ADIS16460 (bias stability
  8 °/h, raw biases about (300, 90, 1000) °/h).
- Urban (Table 3, RMS deg; GNSS / TC / TC-QC): yaw 3.17 / 0.32 / 0.20, pitch 3.34 / 0.46 / 0.44, roll
  6.77 / 0.54 / 0.50; AR success 67% / 93% / 97.8%. Open sky (Table 2, fixed epochs): yaw 0.13 → 0.12, pitch
  0.25 → 0.17, roll 0.29 → 0.21; AR 97% / 95% / 100%. "Success" means ratio > 3, not checked against truth.
- 2 min outage: about 0.8° predicted (residual bias 24 °/h); 2° at 1 m baseline = 4 cm < λ/2, so half-cycle
  slips stay detectable for about 2 min.

### Zhu, Hu, Liu & Zhang 2019, IEEE Sensors J. 19(9):3449: loosely coupled + FDE
- EKF state `[φ, b_g, s_g]` (9); measurements are GNSS heading/pitch from LAMBDA plus accelerometer
  pitch/roll, with line-of-sight and Coriolis accelerations removed using GNSS velocity. Closed loop, updated
  at each GNSS epoch.
- FDE for GNSS attitude, thresholds tuned against a reference IMU: PDOP of fixed satellites > 7,
  baseline-length error > 0.06 m (heading), heading σ > 4°, plus a chi-square innovation test. All outliers
  were rejected; heading 0.2° in a challenged environment, 1.12 m baseline, Xsens MTi-G-710.
- "All outliers rejected" is the abstract's claim, with outliers defined as > 1°; errors up to about 4° remain
  (§V-B), and §IV-B concedes the tests cannot detect all outliers.
- 300 s outage: average accumulated error 2.37° heading, 0.88° pitch, 1.40° roll.

### Yoder & Humphreys 2022, arXiv:2201.11776: tightly coupled UKF, consumer IMU
- 15-state UKF on SO(3) (position, velocity, attitude, accelerometer and gyro biases as Ornstein-Uhlenbeck,
  τ = 100 s). Every epoch re-resolves the integers (assumes slips every epoch); ILS with an integer-aperture
  test (P_f = 0.001).
- Consumer IMU (BMX055) parameters after hand-tuning up from the datasheet: gyro noise 0.05 °/s/√Hz,
  bias σ 30 °/h. Industrial (3DM-GX5-25): 0.01 °/s/√Hz, 8 °/h.
- EKF linearisation of the baseline only fails when 1σ yaw > about 8°; on their data (attitude error < 2°)
  EKF = UKF. So an EKF is fine for us while the filter is converged.
- **False-fix detection is critical**: a windowed carrier-phase NIS (10 epochs) triggers a soft reset to a
  parallel float-only filter. Without it P_f was 10–24% instead of 0.3–0.4%.
- It is a CDGNSS *positioning* filter against a base station. Its consumer-IMU gains lean on non-holonomic
  (car) constraints, which don't hold for a boat (Table V, config 3). The IMU was calibrated offline.
  False-fix threshold P̄f,Ψ = 10⁻¹⁵; re-seed rules in Table I.
- Results: fix availability 77% unaided → 96.6% consumer IMU → 97.5% industrial; attitude RMS with the
  consumer IMU about 0.26–0.6° (yaw 0.26°). Urban driving, 1.07 m baseline, 5 Hz GNSS.

### Li et al. 2018 (already in this file above): the INS option
- With INS pitch, the ambiguity-function search becomes a 1-D heading search, if the pitch error is under
  `0.125·λ/l` (about 1.5° for our 0.89 m baseline on L1).

### Perov & Shatilov 2020, Sensors 20(8):2203: deep integration (not applicable)
- Gyro-aided vector tracking of inter-antenna phase differences inside the receiver; simulation only. Needs
  access to the tracking loops, which the LC29H doesn't give.

### Eling, Zeimetz & Kuhlmann 2013, GPS Solutions 17:129–138 (doi 10.1007/s10291-012-0266-8): MEMS-aided AFM
The closest match to our solver: ambiguity function method, aided by a MEMS gyro. But: **two baselines**
(2.5 m and 1.3 m), GPS L1/L2 at 10 Hz, so it measures all three angles; we have one baseline at 1 Hz.
- EKF state `[yaw, pitch, roll, gyro bias x/y/z]` (6). The gyro rates drive the prediction directly (no motion
  model); the GNSS attitudes are the measurements; the biases are calibrated on the fly.
- The predicted attitude **limits the AFM search** to a window around it: 100–1,000 candidates instead of
  about 60,000 (Wang 2007's figure for a 2 m baseline, quoted by Eling). A deliberate 10° window (about 250 candidates) took under 50 ms per epoch on a 2.1 GHz laptop.
  The window improves reliability as well as speed: false peaks outside it never compete.
- Every candidate within 90% of the best AFM value goes on a short list, decided by residuals, the
  least-squares variance and the baseline-length error. A condition-number check flags ill-conditioned fixes.
- Accelerometers give pitch and roll to limit the search at first start, which is usually static.
- Results: agriculture, 14,656 epochs, AR success 99.97–99.98%, yaw std 0.052° (GNSS) → 0.033° (EKF);
  urban Bonn, success above 99%, yaw empirical std 0.03–0.1°. Xsens MTi (ARW 3°/√h): up to 1.7° yaw drift
  over 10 min in field experiments, against 1.2° expected from the ARW alone. Urban caveat (Table 3): 26% GNSS
  outliers, 12% EKF outliers, and pitch/roll errors above 2° during gaps.

### Wang, Liu, Su & Li 2019, Micromachines 10(6):362 (doi 10.3390/mi10060362): loosely coupled full INS
- Conventional loosely coupled MEMS-INS EKF; measurements are GNSS position, velocity, and heading/pitch from a
  dual-antenna receiver (its built-in heading). Yaw 0.2° RMS, pitch 0.3° RMS against SPAN-CPT, on ARM+FPGA.
- Nothing new for us beyond confirming that loose coupling reaches about 0.2° yaw.
