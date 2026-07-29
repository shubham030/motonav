# MotoNav toolkit

Turn raw motorbike/bicycle telemetry logs into accurate, data-driven ride
reports. Point it at a folder of CSVs (an SD card straight out of the
[MotoNav tracker](../firmware/), or any log with a compatible header) and it
discovers every ride, computes honest statistics, and writes a Markdown report
plus a single self-contained HTML dashboard.

- **Zero runtime dependencies** — Python 3.11 standard library only.
- **Zero per-ride configuration** — rides, landmarks, and the mount tilt are all
  detected from the data. No hand-listing ride numbers, no hardcoded place table.

## Install

```bash
cd toolkit
pip install -e .          # or just run it in place, there are no deps
```

## Use

```bash
python -m motonav /path/to/sd-card              # a folder (searched recursively)
python -m motonav ride_42.csv --out out/        # or a single file
python -m motonav rides/ --title "Sunday loop" --accent "#c5f542"
```

Outputs `REPORT.md` and `report.html` in `--out` (default: current directory).

```python
from motonav import discover_rides, summarize
for r in discover_rides("/path/to/sd-card"):
    s = summarize(r.name, r.samples)
    print(r.name, s.distance_km, "km", s.max_lean_deg, "° lean", s.corner_count, "corners")
```

## What it measures

Per ride: distance (glitch-filtered), moving vs stopped time, genuine stop
count, top speed, average moving speed, speed histogram, deepest lean, corner
count with left/right split, GPS-gap count, farthest-from-start, temperature
range, and elevation gain/loss when the log carries altitude.

## Why it's accurate (and the old scripts weren't)

| Problem in ad-hoc scripts | Fix here |
|---|---|
| **Positional CSV parsing** — assumed a fixed column order; adding an `epoch_ms` or `alt` column silently shifted every field after it | **Column-name-driven** schema with an alias table ([`schema.py`](motonav/schema.py)) — reads any firmware revision's layout |
| **Hardcoded ride numbers** per SD card (`segs: [393, 399, ...]`) | **Auto-discovery** ordered by the boot counter in the filename ([`segment.py`](motonav/segment.py)); files that concatenate several boots are split on `t_ms` resets |
| **Single speed threshold** flickered near the cutoff, inflating stop counts | **Hysteresis** (start moving >5 km/h, stop <2 km/h) + a minimum-stop-duration ([`detect.py`](motonav/detect.py)) |
| **Lean zeroed on stopped samples** — a parked bike leans left on its sidestand, skewing every corner one way | Bias measured from **straight-line-while-moving** lean |
| **Raw max speed / raw distance** — one GPS spike set records and inflated totals | Top speed is the 99.5th percentile of moving samples; distance rejects steps whose *implied speed* is impossible ([`geo.py`](motonav/geo.py)) |
| **A single global sample rate** for durations | **Per-sample dt** from timestamps, so variable-rate logs still total correctly |
| **Hand-typed regional landmark table** | Optional, data-driven labelling — supply a landmarks file or reverse-geocode; always falls back to coordinates ([`landmarks.py`](motonav/landmarks.py)) |

## Input format

CSV with a header row. Required columns (any spelling in the alias table):
`t_ms`, `lat`, `lon`. Everything else is optional and enriches the report when
present: `epoch_ms`, `speed_kmh`, `heading`, `lean`, `pitch`, `sats`, `fix`,
`ax..gz`, `temp`, `alt`, `mag`. See the [firmware CSV spec](../firmware/).

`t_ms` is milliseconds since boot; a row is a usable GPS fix only when `fix >= 1`
and lat/lon are non-zero. When no reliable wall-clock (`epoch_ms`) is present,
durations are reported boot-relative and the report says so.

## Test

```bash
pip install pytest
python -m pytest            # 19 tests, synthetic ground-truth + edge cases
```

Tests generate synthetic rides with known corners, stops, and injected GPS
glitches ([`tests/synth.py`](tests/synth.py)), so detection is checked against
ground truth rather than a fixture blob.

## License

PolyForm Noncommercial 1.0.0 — noncommercial use only; commercial use reserved. See [../LICENSE](../LICENSE).
