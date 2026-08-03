# Lean-angle estimation

Lean angle isn't measured directly — it's derived from the accelerometer, gyro, and GPS.
The current complementary filter under-reads lean in corners. This note records the
estimators that were evaluated and the approach planned to replace it. The lean is computed
from the sensor data the device already records, so the same method fits both the report
toolkit and the firmware.

Everything here is reproducible on the example ride set in
[`../../toolkit/examples/goa-chorla/`](../../toolkit/examples/goa-chorla) — 12 sample rides
used as the reference dataset throughout.

## Why the accelerometer under-reads lean

In a steady corner the bike leans just enough that gravity and the cornering force sum to
point straight down through the frame. A frame-mounted accelerometer only sees that sum, so
it reads upright regardless of lean — the lean and the centripetal force cancel. (Same reason
an aircraft attitude sensor reads wings-level in a coordinated turn.)

A better filter doesn't fix this; a better input does. Three signals carry the lean the
accelerometer misses:

| signal | formula | needs |
|---|---|---|
| coordinated-turn | `atan(V·ω/g)` | GPS speed + gyro yaw |
| accel-magnitude | `acos(1/\|a\|)` | IMU only (works with no GPS) |
| gyro-ratio | `atan(ω_y/ω_z)` | gyro only |

## What was tried

`shootout.py` runs eight estimators across the example rides, each scored against an
independent GPS-course reference. `eval.py` plots the per-ride comparison.

![Filter comparison](figures/filters_ride12.png)

| estimator | source | median r |
|---|---|--:|
| accel-direction complementary (current) | IMU | 0.08 |
| Mahony (quaternion) | IMU | 0.34 |
| accel-magnitude | IMU | 0.42 |
| coordinated-turn | IMU+GPS | 0.57 |
| 2021 weighted EKF | IMU+GPS | 0.21 |
| 2022 two-step KF | IMU+GPS | 0.03 |
| frequency-separation | IMU | 0.47 |

Swapping the filter alone (Mahony) doesn't help; the coordinated-turn term does; and
accel-magnitude recovers corner lean with no GPS at all.

## Planned approach

A 2-state filter (roll + gyro bias) whose measurement depends on GPS availability:

- with a fix: coordinated-turn term, blended with the gyro-ratio at high lean
- without a fix: accel-magnitude fallback
- both distrusted under braking

This keeps working through GPS dropouts, which a pure-GPS estimate does not. `combined.py`
holds the evaluation and a forced-dropout figure.

![Combined estimator](figures/combined_4rides.png)
![GPS-dropout behaviour](figures/combined_dropout.png)

Lean is zeroed from straight-line-while-moving samples, not stopped samples — a parked bike
sits on its sidestand and reports a false ~15° lean.

## Validation against road geometry

`routecheck.py` checks the estimate against the road, independent of the IMU: a corner of
radius `r` at speed `v` requires `atan(v²/(r·g))` of lean, computed from GPS curvature. On the
example ride:

| | correlation vs road geometry |
|---|--:|
| current filter | 0.19 |
| planned estimator | 0.84 |

| corner | radius | speed | geometry | estimator | current |
|---|--:|--:|--:|--:|--:|
| sweeper | 110 m | 61 km/h | 13° | 12° | 5° |
| hairpin | 42 m | 42 km/h | 16° | 19° | 3° |

Recomputing lean on the example ride raises the deepest lean from 23° to 33° and the corner
count from 53 to 125 — corners that were too shallow in the current data to register.

## Reproducing

`make_report.py` recomputes lean for the example rides and writes patched CSVs to
`out/gc_fused/`, which feed the report toolkit. The mounting frame is reconstructed from the
log (up from rest gravity, forward from the 4-way pick that matches the logged lean).

| script | purpose |
|---|---|
| `eval.py` | per-ride filter comparison plot |
| `shootout.py` | 8-estimator comparison across the example rides |
| `combined.py` | the estimator + evaluation + GPS-dropout figure |
| `make_report.py` | recompute lean → patched CSVs in `out/gc_fused/` |
| `routecheck.py` | route-geometry check |

Run each from this directory (`python3.11 <script>.py`); outputs go to `out/` (gitignored).
Requires `numpy` and `matplotlib`. `routecheck.py` expects `make_report.py` to have run first.

## Notes
- The GPS references used for scoring are coarse (~1 Hz), so correlation ceilings near 0.8.
- The gyro-ratio and two-step-KF estimators need the calibrated lateral axis to compare fairly.
- Peaks still spike on the lowest-GPS rides; the clamp/spike handling can be tightened.

## References
1. N. Mimmo, M. Zanzi, "High-Performance Motorbike Lean Angle Estimation", arXiv:2302.06265
   (2023). Coordinated-manoeuvre estimator: `φ = atan(V·χ̇/g)` fused with the gyro in an EKF.
   https://arxiv.org/abs/2302.06265
2. "Roll Angle Estimation of a Motorcycle through Inertial Measurements", *Sensors* (MDPI), 2021.
   EKF `[φ, gyro-bias]`, weighted measurement `W·φ_d + (1−W)·φ_ω`.
   https://pmc.ncbi.nlm.nih.gov/articles/PMC8512544/
3. "Estimating the Roll Angle for a Two-Wheeled Single-Track Vehicle Using a Kalman Filter", 2022.
   Two-step KF; yaw from `√((a_y²+a_z²−g²))/v`. https://pmc.ncbi.nlm.nih.gov/articles/PMC9694013/
