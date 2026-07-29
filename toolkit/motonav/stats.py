"""Roll a ride's samples up into a `RideStats` summary — the numbers a report
prints. Everything is derived; nothing is hand-entered per ride."""
from __future__ import annotations

import statistics
from dataclasses import dataclass, field
from typing import Optional

from . import detect, geo
from .schema import Sample

# Speed histogram edges (km/h); last bucket is open-ended.
SPEED_BUCKETS = (0, 20, 40, 60, 80, 100, 999)


@dataclass(slots=True)
class RideStats:
    name: str
    samples: int
    fixes: int
    duration_s: float

    distance_km: float
    moving_s: float
    stopped_s: float
    stops: int

    top_speed_kmh: float
    avg_moving_kmh: float
    speed_hist: list[int]

    max_lean_deg: float
    corner_count: int
    corners_left: int
    corners_right: int
    mount_bias_deg: float

    gps_gaps: int
    farthest_km: float          # farthest fix from the start point
    start: Optional[tuple[float, float]] = None
    end: Optional[tuple[float, float]] = None
    bbox: Optional[tuple[float, float, float, float]] = None  # min_lat,min_lon,max_lat,max_lon

    temp_c: Optional[tuple[float, float]] = None   # (lo, hi)
    alt_gain_m: Optional[float] = None
    alt_loss_m: Optional[float] = None
    has_wall_clock: bool = False
    epoch_ms_start: Optional[int] = None

    warnings: list[str] = field(default_factory=list)


def _speed_hist(samples: list[Sample]) -> list[int]:
    hist = [0] * (len(SPEED_BUCKETS) - 1)
    for s in samples:
        for b in range(len(hist)):
            if SPEED_BUCKETS[b] <= s.speed_kmh < SPEED_BUCKETS[b + 1]:
                hist[b] += 1
                break
    return hist


def _elevation(track: list[Sample]) -> tuple[Optional[float], Optional[float]]:
    """Cumulative climb/descent from `alt`, if the firmware logged it.

    A small dead-band rejects GPS-altitude jitter (typically ±several metres)
    so a flat road doesn't accumulate hundreds of phantom metres.
    """
    alts = [s.alt for s in track if s.alt is not None]
    if len(alts) < 2:
        return None, None
    gain = loss = 0.0
    dead = 1.0
    ref = alts[0]
    for a in alts[1:]:
        d = a - ref
        if abs(d) < dead:
            continue
        if d > 0:
            gain += d
        else:
            loss += -d
        ref = a
    return round(gain), round(loss)


def summarize(name: str, samples: list[Sample]) -> RideStats:
    """Full statistical summary of one ride. Safe on sparse/no-fix logs."""
    warnings: list[str] = []
    track = geo.fixed_track(samples)
    dur_s = (samples[-1].t_ms - samples[0].t_ms) / 1000.0 if len(samples) > 1 else 0.0

    bias = detect.mount_bias(samples)
    mot = detect.motion(samples)
    corner_list = detect.corners(samples, bias)

    moving_speeds = [s.speed_kmh for s in detect_moving(samples)]
    top_speed = _robust_top_speed(samples)
    avg_moving = round(statistics.mean(moving_speeds), 1) if moving_speeds else 0.0

    farthest = 0.0
    bbox = start = end = None
    if track:
        start = (round(track[0].lat, 6), round(track[0].lon, 6))
        end = (round(track[-1].lat, 6), round(track[-1].lon, 6))
        lats = [s.lat for s in track]
        lons = [s.lon for s in track]
        bbox = (min(lats), min(lons), max(lats), max(lons))
        farthest = round(max(geo.haversine_km(track[0].lat, track[0].lon, s.lat, s.lon)
                             for s in track), 2)
    elif not any(s.has_fix for s in samples):
        warnings.append("no usable GPS fixes — IMU-only log")

    temps = [s.temp for s in samples if s.temp is not None]
    gain, loss = _elevation(track)
    has_clock = any(s.has_epoch for s in samples)
    if not has_clock and samples:
        warnings.append("no reliable wall-clock (RTC absent/backup lost) — durations are boot-relative")

    return RideStats(
        name=name,
        samples=len(samples),
        fixes=len(track),
        duration_s=round(dur_s, 1),
        distance_km=round(geo.track_distance_km(track), 2),
        moving_s=round(mot.moving_s, 1),
        stopped_s=round(mot.stopped_s, 1),
        stops=mot.stops,
        top_speed_kmh=top_speed,
        avg_moving_kmh=avg_moving,
        speed_hist=_speed_hist(samples),
        max_lean_deg=detect.max_lean_deg(samples, bias),
        corner_count=len(corner_list),
        corners_left=sum(1 for c in corner_list if c.direction == "L"),
        corners_right=sum(1 for c in corner_list if c.direction == "R"),
        mount_bias_deg=round(bias, 1),
        gps_gaps=len(geo.gps_gaps(track)),
        farthest_km=farthest,
        start=start,
        end=end,
        bbox=bbox,
        temp_c=(round(min(temps), 1), round(max(temps), 1)) if temps else None,
        alt_gain_m=gain,
        alt_loss_m=loss,
        has_wall_clock=has_clock,
        epoch_ms_start=next((s.epoch_ms for s in samples if s.has_epoch), None),
        warnings=warnings,
    )


def detect_moving(samples: list[Sample]) -> list[Sample]:
    mask = detect.moving_mask(samples)
    return [s for s, m in zip(samples, mask) if m]


def _robust_top_speed(samples: list[Sample]) -> float:
    """Top speed as the 99.5th percentile of moving samples, not the raw max —
    a lone GPS spike shouldn't set the record. Falls back to max when sparse."""
    speeds = sorted(s.speed_kmh for s in detect_moving(samples))
    if not speeds:
        return 0.0
    if len(speeds) < 20:
        return round(speeds[-1], 1)
    idx = min(len(speeds) - 1, int(len(speeds) * 0.995))
    return round(speeds[idx], 1)
