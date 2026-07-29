"""Column-name-driven schema for MotoNav telemetry CSVs.

The original tooling parsed rows *positionally* — it assumed a fixed 17-column
layout. That breaks the moment the firmware adds a column (an `epoch_ms` wall
clock, a baro `alt`, ...), silently shifting every field after it. This module
maps CSV *header names* to canonical fields via an alias table, so a log from
any firmware revision (columns added, removed, or reordered) parses correctly.

Add a new field by extending `ALIASES` — nothing downstream needs to change.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

# Canonical field -> accepted header spellings (compared case-insensitively,
# after stripping whitespace and surrounding units like "(deg)").
ALIASES: dict[str, tuple[str, ...]] = {
    "t_ms":      ("t_ms", "t", "millis", "uptime_ms", "ms", "time_ms_boot"),
    "epoch_ms":  ("epoch_ms", "epoch", "unix_ms", "utc_ms", "epochms"),
    "lat":       ("lat", "latitude", "gps_lat"),
    "lon":       ("lon", "lng", "long", "longitude", "gps_lon"),
    "speed_kmh": ("speed_kmh", "speed", "kmh", "spd", "gps_speed", "velocity"),
    "heading":   ("heading", "course", "bearing", "cog", "track"),
    "lean":      ("lean", "roll", "lean_deg", "lean_angle", "bank"),
    "pitch":     ("pitch", "pitch_deg", "tilt"),
    "sats":      ("sats", "satellites", "nsat", "num_sats"),
    "fix":       ("fix", "gps_fix", "fix_quality", "has_fix"),
    "ax":        ("ax", "accel_x", "acc_x"),
    "ay":        ("ay", "accel_y", "acc_y"),
    "az":        ("az", "accel_z", "acc_z"),
    "gx":        ("gx", "gyro_x"),
    "gy":        ("gy", "gyro_y"),
    "gz":        ("gz", "gyro_z"),
    "temp":      ("temp", "temperature", "temp_c", "tempc"),
    "mag":       ("mag", "compass", "heading_mag", "mag_heading"),
    "alt":       ("alt", "altitude", "alt_m", "elev", "elevation", "gps_alt"),
}

# Fields that must be present (under some alias) for a log to be parseable at
# all. Everything else is optional and defaults to None when the column is
# absent — code that consumes a Sample must handle None (helpers below do).
REQUIRED = ("t_ms", "lat", "lon")

INT_FIELDS = frozenset({"t_ms", "epoch_ms", "sats", "fix"})


def _normalize(header: str) -> str:
    """Lower-case, strip whitespace and a trailing unit in parens/brackets.

    "Speed (km/h)" -> "speed (km/h)" is not matched by an alias, so we also
    strip the parenthetical: -> "speed". Keeps the alias table small.
    """
    h = header.strip().lower()
    for opener in ("(", "["):
        cut = h.find(opener)
        if cut > 0:
            h = h[:cut]
    return h.strip()


def build_column_map(header: list[str]) -> dict[str, int]:
    """Map canonical field -> column index for a given CSV header row.

    Later columns win on a tie so a duplicated header spelling doesn't crash;
    unknown columns are ignored. Raises ValueError if a REQUIRED field has no
    matching column (the caller reports which file/header failed).
    """
    lookup: dict[str, str] = {}
    for canonical, spellings in ALIASES.items():
        for spelling in spellings:
            lookup[spelling] = canonical

    col_map: dict[str, int] = {}
    for idx, raw in enumerate(header):
        canonical = lookup.get(_normalize(raw))
        if canonical is not None:
            col_map[canonical] = idx

    missing = [f for f in REQUIRED if f not in col_map]
    if missing:
        raise ValueError(
            f"CSV header is missing required field(s) {missing}; "
            f"saw columns {header!r}"
        )
    return col_map


@dataclass(slots=True)
class Sample:
    """One telemetry row. Optional fields are None when the source lacks them."""

    t_ms: int
    lat: float
    lon: float
    epoch_ms: Optional[int] = None
    speed_kmh: float = 0.0
    heading: float = 0.0
    lean: Optional[float] = None
    pitch: Optional[float] = None
    sats: int = 0
    fix: int = 0
    temp: Optional[float] = None
    alt: Optional[float] = None
    mag: Optional[float] = None
    imu: Optional[tuple[float, float, float, float, float, float]] = field(
        default=None, repr=False
    )  # (ax, ay, az, gx, gy, gz) when present

    @property
    def has_fix(self) -> bool:
        """A usable GPS fix: receiver reports a lock AND lat/lon are non-zero.

        Cold-start and tunnel rows carry IMU data but sit at (0, 0) with fix=0.
        """
        return self.fix >= 1 and self.lat != 0.0 and self.lon != 0.0

    @property
    def has_epoch(self) -> bool:
        """True when a plausible real wall-clock is present (any date from ~2014).

        Firmware without an RTC — or one whose backup cell died — writes no
        epoch, or a bogus one (0, or boot-relative). Callers fall back to
        boot-relative `t_ms` when this is False. The cutoff only rejects
        clearly-invalid values; it must accept ordinary GPS logs from any year
        (e.g. a 2023 bike computer), so it is deliberately low.
        """
        return self.epoch_ms is not None and self.epoch_ms > 1_400_000_000_000
