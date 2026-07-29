"""Synthetic telemetry generators for tests — no real ride data required.

`make_ride_csv` writes a physically-plausible log: a straight-line ride at a
given speed with an optional set of injected corners, stops, and a GPS glitch,
so detection code can be checked against known ground truth.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class RideSpec:
    hz: float = 10.0
    duration_s: float = 120.0
    speed_kmh: float = 40.0
    start_lat: float = 15.4000
    start_lon: float = 73.8666
    heading_deg: float = 90.0        # due east
    mount_bias_deg: float = 3.0      # tilted mount
    corners: list[tuple[float, float, float]] = field(default_factory=list)
    # each corner: (start_s, duration_s, signed_lean_deg)
    stops: list[tuple[float, float]] = field(default_factory=list)
    # each stop: (start_s, duration_s)
    glitch_at_s: float | None = None  # inject one teleport fix here
    include_epoch: bool = False
    columns: tuple[str, ...] | None = None  # override header order/names


DEFAULT_COLS = ("t_ms", "lat", "lon", "speed_kmh", "heading", "lean", "pitch",
                "sats", "fix", "ax", "ay", "az", "gx", "gy", "gz", "temp", "mag")


def _lean_at(t: float, spec: RideSpec) -> float:
    for start, dur, deg in spec.corners:
        if start <= t < start + dur:
            return deg + spec.mount_bias_deg
    return spec.mount_bias_deg


def _stopped_at(t: float, spec: RideSpec) -> bool:
    return any(start <= t < start + dur for start, dur in spec.stops)


def generate_rows(spec: RideSpec) -> list[dict]:
    rows: list[dict] = []
    n = int(spec.duration_s * spec.hz)
    dt = 1.0 / spec.hz
    lat, lon = spec.start_lat, spec.start_lon
    epoch0 = 1_760_000_000_000  # a plausible 2025 wall clock
    for i in range(n):
        t = i * dt
        stopped = _stopped_at(t, spec)
        speed = 0.0 if stopped else spec.speed_kmh
        # advance position along heading at `speed`
        if not stopped:
            km = speed * dt / 3600.0
            dlat = km / 111.32 * math.cos(math.radians(spec.heading_deg))
            dlon = km / (111.32 * math.cos(math.radians(lat))) * math.sin(math.radians(spec.heading_deg))
            lat += dlat
            lon += dlon
        rlat, rlon = lat, lon
        if spec.glitch_at_s is not None and abs(t - spec.glitch_at_s) < dt / 2:
            rlat, rlon = lat + 0.05, lon + 0.05  # ~7 km teleport for one sample
        row = {
            "t_ms": int(t * 1000), "lat": f"{rlat:.6f}", "lon": f"{rlon:.6f}",
            "speed_kmh": f"{speed:.1f}", "heading": f"{spec.heading_deg:.1f}",
            "lean": f"{_lean_at(t, spec):.1f}", "pitch": "0.0",
            "sats": "9", "fix": "1", "ax": "0", "ay": "0", "az": "1",
            "gx": "0", "gy": "0", "gz": "0", "temp": "31.0", "mag": f"{spec.heading_deg:.1f}",
        }
        if spec.include_epoch:
            row["epoch_ms"] = str(epoch0 + int(t * 1000))
        rows.append(row)
    return rows


def write_csv(path: str, spec: RideSpec) -> str:
    rows = generate_rows(spec)
    cols = list(spec.columns) if spec.columns else list(DEFAULT_COLS)
    if spec.include_epoch and "epoch_ms" not in cols:
        cols.append("epoch_ms")
    with open(path, "w", newline="") as f:
        f.write(",".join(cols) + "\n")
        for r in rows:
            f.write(",".join(str(r.get(c, "")) for c in cols) + "\n")
    return path
