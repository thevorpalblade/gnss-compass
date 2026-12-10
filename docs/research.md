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
