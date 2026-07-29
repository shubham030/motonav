"""Ride-event detection: motion, stops, mount bias, and cornering.

Every function here is tuned for *accuracy over a raw single threshold*, which
is where the original scripts drifted:

- moving/stopped uses **hysteresis** (two thresholds), so a bike hovering at the
  cutoff in traffic doesn't rack up dozens of phantom stops;
- durations use **per-sample dt** from timestamps, not one global average, so a
  variable-rate log (the firmware skips rows when the SD is busy) still totals
  correctly;
- lean is **de-biased** by the resting mount tilt measured from *stopped &
  upright* samples (robust median), not the whole-ride median which a long lean
  would skew;
- a corner is a **sustained** lean event, not a single spiky sample, so IMU
  noise and speed bumps don't inflate the corner count.
"""
from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Optional

from .geo import haversine_km
from .schema import Sample

# Hysteresis band for motion (km/h): start "moving" above ON, only fall back to
# "stopped" below OFF. The gap absorbs GPS speed noise around walking pace.
MOVE_ON_KMH = 5.0
MOVE_OFF_KMH = 2.0
# A stop only *counts* once it lasts this long — a slow crawl through a junction
# is not a stop; a red light is.
MIN_STOP_S = 15.0
# Cornering: a lean past this magnitude, sustained at least this long.
CORNER_LEAN_DEG = 10.0
CORNER_MIN_S = 0.4
# Guard against IMU spikes / logging errors reporting a physically impossible
# lean. Anything beyond this is clamped out of max-lean and corner detection.
LEAN_SANITY_DEG = 70.0


def sample_dts(samples: list[Sample], cap_s: float = 5.0) -> list[float]:
    """Per-step dt in seconds, aligned to `samples` (first entry is the median).

    A gap longer than `cap_s` (SD stall, GPS dropout) is capped so it doesn't
    dominate moving/stopped totals with time nothing was really happening.
    """
    if len(samples) < 2:
        return [0.0] * len(samples)
    raw = [(b.t_ms - a.t_ms) / 1000.0 for a, b in zip(samples, samples[1:])]
    typical = statistics.median(d for d in raw if d > 0) if any(d > 0 for d in raw) else 0.1
    capped = [min(max(d, 0.0), cap_s) for d in raw]
    return [typical, *capped]


def _heading_rate(a: Sample, b: Sample) -> float:
    """Absolute heading change between two samples, degrees (wrapped to 0-180)."""
    return abs((b.heading - a.heading + 180.0) % 360.0 - 180.0)


def mount_bias(samples: list[Sample]) -> float:
    """Mount-tilt offset to subtract from `lean`, in degrees.

    The reference is **straight-line-while-moving** lean, NOT stopped lean: a
    parked bike rests on its sidestand leaning hard left, so stopped samples
    report the sidestand angle, not the mount tilt — subtracting that skews
    every corner one way. Riding upright in a straight line isolates the true
    mount bias. Falls back to the median of all moving lean, then all lean.
    """
    leans = [s.lean for s in samples if s.lean is not None and abs(s.lean) < LEAN_SANITY_DEG]
    if not leans:
        return 0.0
    straight = [
        b.lean for a, b in zip(samples, samples[1:])
        if b.lean is not None and abs(b.lean) < LEAN_SANITY_DEG
        and b.speed_kmh > MOVE_ON_KMH and _heading_rate(a, b) < 3.0
    ]
    if len(straight) >= 30:
        return statistics.median(straight)
    moving = [s.lean for s in samples
              if s.lean is not None and s.speed_kmh > MOVE_ON_KMH and abs(s.lean) < LEAN_SANITY_DEG]
    if len(moving) >= 30:
        return statistics.median(moving)
    return statistics.median(leans)


def moving_mask(samples: list[Sample]) -> list[bool]:
    """Per-sample moving flag via speed hysteresis (see MOVE_ON/OFF)."""
    mask: list[bool] = []
    moving = False
    for s in samples:
        if moving and s.speed_kmh < MOVE_OFF_KMH:
            moving = False
        elif not moving and s.speed_kmh > MOVE_ON_KMH:
            moving = True
        mask.append(moving)
    return mask


@dataclass(slots=True)
class Motion:
    moving_s: float
    stopped_s: float
    stops: int          # discrete stops of at least MIN_STOP_S


def motion(samples: list[Sample]) -> Motion:
    """Moving vs stopped time, and the count of genuine stops."""
    mask = moving_mask(samples)
    dts = sample_dts(samples)
    moving_s = sum(dt for dt, m in zip(dts, mask) if m)
    stopped_s = sum(dt for dt, m in zip(dts, mask) if not m)

    stops = 0
    run = 0.0
    for dt, m in zip(dts, mask):
        if m:
            if run >= MIN_STOP_S:
                stops += 1
            run = 0.0
        else:
            run += dt
    if run >= MIN_STOP_S:  # ended stopped
        stops += 1
    return Motion(moving_s=moving_s, stopped_s=stopped_s, stops=stops)


@dataclass(slots=True)
class Corner:
    peak_deg: float      # de-biased peak lean magnitude
    direction: str       # "L" or "R"
    duration_s: float


def corners(samples: list[Sample], bias: Optional[float] = None) -> list[Corner]:
    """Detect sustained cornering events from de-biased lean.

    A corner is a contiguous run of samples whose de-biased lean stays past
    CORNER_LEAN_DEG in one direction for at least CORNER_MIN_S. Direction flips
    end the current corner and may start a new one.
    """
    if bias is None:
        bias = mount_bias(samples)
    dts = sample_dts(samples)

    found: list[Corner] = []
    run_dir = 0            # -1, 0, +1
    run_s = 0.0
    run_peak = 0.0

    def flush() -> None:
        nonlocal run_dir, run_s, run_peak
        if run_dir != 0 and run_s >= CORNER_MIN_S:
            found.append(Corner(round(run_peak, 1), "R" if run_dir > 0 else "L", round(run_s, 2)))
        run_dir, run_s, run_peak = 0, 0.0, 0.0

    for s, dt in zip(samples, dts):
        if s.lean is None:
            flush()
            continue
        v = s.lean - bias
        if abs(v) > LEAN_SANITY_DEG:  # sensor spike
            flush()
            continue
        d = 1 if v > CORNER_LEAN_DEG else (-1 if v < -CORNER_LEAN_DEG else 0)
        if d == 0:
            flush()
            continue
        if d != run_dir:
            flush()
            run_dir = d
        run_s += dt
        run_peak = max(run_peak, abs(v))
    flush()
    return found


def _accel_mag(s: Sample) -> Optional[float]:
    if s.imu is None:
        return None
    ax, ay, az = s.imu[0], s.imu[1], s.imu[2]
    return math.sqrt(ax * ax + ay * ay + az * az)


def roughness_series(samples: list[Sample], window: int = 10) -> list[float]:
    """Per-sample surface roughness = rolling std of accel magnitude (g).

    A smooth road holds ~1 g steadily (low std); broken tarmac and dirt shake
    the chassis so the magnitude scatters (high std). 0.0 where there is no IMU.

    O(n) via prefix sums — trips log hundreds of thousands of samples, so a
    naive per-window std is too slow.
    """
    n = len(samples)
    half = max(1, window // 2)
    mags = [_accel_mag(s) for s in samples]
    psum = [0.0] * (n + 1)
    psq = [0.0] * (n + 1)
    pcnt = [0] * (n + 1)
    for i, m in enumerate(mags):
        v = m or 0.0
        psum[i + 1] = psum[i] + v
        psq[i + 1] = psq[i] + v * v
        pcnt[i + 1] = pcnt[i] + (1 if m is not None else 0)

    out = [0.0] * n
    for i in range(n):
        lo, hi = max(0, i - half), min(n, i + half + 1)
        c = pcnt[hi] - pcnt[lo]
        if c >= 3:
            mean = (psum[hi] - psum[lo]) / c
            var = (psq[hi] - psq[lo]) / c - mean * mean
            out[i] = math.sqrt(var) if var > 0 else 0.0
    return out


def smooth(vals: list[float], w: int = 20) -> list[float]:
    """Trailing moving average — turns spiky roughness into a sustained signal
    so a single pothole isn't mistaken for a rough stretch."""
    out = []
    for i in range(len(vals)):
        seg = vals[max(0, i - w):i + 1]
        out.append(sum(seg) / len(seg))
    return out


# Absolute floors so a very smooth ride's median doesn't classify good tarmac as
# rough. Effective thresholds are max(floor, k * ride-median).
ROUGH_FLOOR_G = 0.18
OFFROAD_FLOOR_G = 0.35


def surface_thresholds(roughness: list[float]) -> tuple[float, float]:
    """(rough, off-road) roughness cutoffs, auto-scaled to the ride's median so
    the detector adapts to a bumpy bike or a hard mount."""
    nonzero = [r for r in roughness if r > 0]
    med = statistics.median(nonzero) if nonzero else 0.1
    return max(ROUGH_FLOOR_G, 2.0 * med), max(OFFROAD_FLOOR_G, 3.5 * med)


@dataclass(slots=True)
class Surface:
    kind: str            # "rough" | "offroad"
    km: float
    peak_g: float
    at_km: float                       # cumulative distance where it starts
    frm: tuple[float, float]           # (lat, lon)
    to: tuple[float, float]


def surface_sections(track: list[Sample], min_km: float = 0.15,
                     rough_t: Optional[float] = None,
                     offroad_t: Optional[float] = None,
                     corridor_km: float = 1.0) -> list[Surface]:
    """Extract sustained rough / off-road stretches from a fixed GPS track.

    Roughness is smoothed, then contiguous runs above the rough threshold are
    grouped; a run that ever crosses the off-road threshold is labelled
    off-road (dirt), else rough (broken tarmac). Runs shorter than `min_km` are
    dropped as noise (a lone speed bump).

    Pass explicit `rough_t`/`offroad_t` (computed from the WHOLE trip) so a file
    that is entirely dirt is still flagged — auto-scaling per short segment
    would treat that dirt as its own "normal". They default to this track's own
    thresholds when omitted.
    """
    if len(track) < 5:
        return []
    rs = roughness_series(track)
    rough = smooth(rs)
    if rough_t is None or offroad_t is None:
        rough_t, offroad_t = surface_thresholds(rs)
    cls = [2 if v > offroad_t else (1 if v > rough_t else 0) for v in rough]

    # Per-step distance with GPS gaps removed: a jump beyond `gap_km` is the
    # receiver losing lock, not travel, so it neither adds distance nor lets a
    # rough run span it. Detecting on the continuous track (not per file) with
    # this break rejoins a dirt road the GPS blipped through — the fragmentation
    # that made off-road undercount — without merging unrelated stretches.
    gap_km = 0.5
    n = len(track)
    step = [0.0] * n
    is_break = [False] * n
    for j in range(1, n):
        d = haversine_km(track[j - 1].lat, track[j - 1].lon, track[j].lat, track[j].lon)
        if d > gap_km:
            is_break[j] = True
        else:
            step[j] = d
    cum = [0.0] * n
    for j in range(1, n):
        cum[j] = cum[j - 1] + step[j]

    sections: list[Surface] = []
    i = 0
    while i < n:
        if cls[i] == 0:
            i += 1
            continue
        j = i + 1
        while j < n and cls[j] >= 1 and not is_break[j]:
            j += 1
        km = cum[j - 1] - cum[i]
        if km >= min_km:
            kind = "offroad" if max(cls[i:j]) >= 2 else "rough"
            sections.append(Surface(
                kind=kind, km=round(km, 2), peak_g=round(max(rough[i:j]), 2),
                at_km=round(cum[i], 1),
                frm=(round(track[i].lat, 5), round(track[i].lon, 5)),
                to=(round(track[j - 1].lat, 5), round(track[j - 1].lon, 5))))
        i = j

    # Merge off-road stretches a short hop apart into one dirt CORRIDOR: a dirt
    # road is the whole road, and the smoother patches between its hard bits are
    # still that same dirt. Only merges when a side is off-road, so rough tarmac
    # never chains into a giant run. This makes off-road report the corridor
    # length (e.g. a there-and-back to a viewpoint), not just the roughest spots.
    if not sections:
        return sections
    merged = [sections[0]]
    for s in sections[1:]:
        prev = merged[-1]
        gap = s.at_km - (prev.at_km + prev.km)
        if gap < corridor_km and (s.kind == "offroad" or prev.kind == "offroad"):
            prev.km = round((s.at_km + s.km) - prev.at_km, 2)
            prev.peak_g = max(prev.peak_g, s.peak_g)
            prev.kind = "offroad"
            prev.to = s.to
        else:
            merged.append(s)
    return merged


@dataclass(slots=True)
class Jolt:
    peak_g: float
    at_km: float
    speed_kmh: float
    lat: float
    lon: float


def jolt_events(track: list[Sample], threshold_g: float = 2.0,
                sep_km: float = 0.08) -> list[Jolt]:
    """Hard jolts — accel-magnitude spikes past `threshold_g` (a deep pothole,
    a kerb hit, a hard emergency stop). At rest the magnitude is 1 g, so 2 g+ is
    a real impact. Spikes within `sep_km` are one event, reported at its peak,
    sorted worst-first with the speed it happened at (fast + hard = a scare)."""
    if len(track) < 2:
        return []
    cum = [0.0] * len(track)
    for j in range(1, len(track)):
        cum[j] = cum[j - 1] + haversine_km(
            track[j - 1].lat, track[j - 1].lon, track[j].lat, track[j].lon)

    events: list[Jolt] = []
    cur: Optional[Jolt] = None
    for i, s in enumerate(track):
        m = _accel_mag(s)
        if m is None or m < threshold_g:
            continue
        if cur is not None and cum[i] - cur.at_km < sep_km:
            if m > cur.peak_g:
                cur.peak_g, cur.at_km = m, cum[i]
                cur.speed_kmh, cur.lat, cur.lon = s.speed_kmh, s.lat, s.lon
        else:
            if cur is not None:
                events.append(cur)
            cur = Jolt(m, cum[i], s.speed_kmh, s.lat, s.lon)
    if cur is not None:
        events.append(cur)
    for e in events:
        e.peak_g = round(e.peak_g, 2)
        e.at_km = round(e.at_km, 1)
        e.speed_kmh = round(e.speed_kmh)
        e.lat, e.lon = round(e.lat, 5), round(e.lon, 5)
    return sorted(events, key=lambda e: -e.peak_g)


def max_lean_deg(samples: list[Sample], bias: Optional[float] = None) -> float:
    """Deepest sane, de-biased lean magnitude across the ride (0 if no lean)."""
    if bias is None:
        bias = mount_bias(samples)
    vals = [
        abs(s.lean - bias) for s in samples
        if s.lean is not None and abs(s.lean - bias) < LEAN_SANITY_DEG
    ]
    return round(max(vals), 1) if vals else 0.0
