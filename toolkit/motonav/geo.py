"""Geographic primitives and honest, glitch-filtered distance integration.

The GPS occasionally reports a single wildly-wrong fix (a "teleport") — a few
hundred metres to kilometres off, for one sample, then back. Integrating raw
point-to-point distance over those spikes inflates the total. We reject a step
whose *implied speed* is impossible for the vehicle, which is more robust than
a fixed distance threshold because it scales with the (variable) sample gap.
"""
from __future__ import annotations

import math
from typing import Optional

from .schema import Sample

EARTH_KM = 6371.0088
# A step implying more than this speed is a fix glitch, not motion. 300 km/h is
# comfortably above any bike yet well below GPS-spike implied speeds.
MAX_IMPLIED_KMH = 300.0
# Absolute backstop for steps with no usable dt (equal timestamps): a single
# GPS sample never moves this far legitimately at ~10 Hz.
MAX_STEP_KM = 0.5


def haversine_km(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_KM * math.asin(math.sqrt(a))


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Initial bearing from point 1 to point 2, degrees clockwise from north."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def _is_glitch(step_km: float, dt_s: float) -> bool:
    if dt_s <= 0:
        return step_km > MAX_STEP_KM
    implied_kmh = step_km / (dt_s / 3600.0)
    return implied_kmh > MAX_IMPLIED_KMH


def fixed_track(samples: list[Sample]) -> list[Sample]:
    """Return only usable-fix samples, dropping teleport outliers.

    Keeps the previous *kept* point as the reference so a glitch never becomes
    the anchor that rejects the following good fix.
    """
    track: list[Sample] = []
    prev: Optional[Sample] = None
    for s in samples:
        if not s.has_fix:
            continue
        if prev is not None:
            step = haversine_km(prev.lat, prev.lon, s.lat, s.lon)
            dt = (s.t_ms - prev.t_ms) / 1000.0
            if _is_glitch(step, dt):
                continue
        track.append(s)
        prev = s
    return track


def track_distance_km(track: list[Sample]) -> float:
    """Sum consecutive distances over an already glitch-filtered track."""
    total = 0.0
    for a, b in zip(track, track[1:]):
        total += haversine_km(a.lat, a.lon, b.lat, b.lon)
    return total


def gps_gaps(track: list[Sample], gap_km: float = 0.25) -> list[tuple[Sample, Sample]]:
    """Consecutive fixes separated by more than `gap_km` — spans the receiver
    missed (cold-start, tunnel, power cycle). Returned as (before, after) pairs
    so a report can bridge or annotate them."""
    gaps: list[tuple[Sample, Sample]] = []
    for a, b in zip(track, track[1:]):
        if haversine_km(a.lat, a.lon, b.lat, b.lon) > gap_km:
            gaps.append((a, b))
    return gaps
