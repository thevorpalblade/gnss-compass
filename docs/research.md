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
