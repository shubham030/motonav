"""Parse telemetry CSVs into `Sample`s, tolerant of real-world log mess.

Real SD logs contain: a partial final row (power yanked mid-write), rows with
NUL bytes or truncated fields, blank lines, and occasionally a second header
(the firmware rebooted and re-opened the same file). Every one of those is
skipped rather than aborting the parse — a dropped ride is worse than a dropped
row.
"""
from __future__ import annotations

import csv
from typing import Iterable, Optional

from .schema import Sample, build_column_map


def _num(row: list[str], col_map: dict[str, int], field: str) -> Optional[float]:
    idx = col_map.get(field)
    if idx is None or idx >= len(row):
        return None
    text = row[idx].strip()
    if not text:
        return None
    try:
        return float(text)
    except ValueError:
        return None


def _row_to_sample(row: list[str], col_map: dict[str, int]) -> Optional[Sample]:
    t_ms = _num(row, col_map, "t_ms")
    lat = _num(row, col_map, "lat")
    lon = _num(row, col_map, "lon")
    if t_ms is None or lat is None or lon is None:
        return None

    def opt(field: str) -> Optional[float]:
        return _num(row, col_map, field)

    imu_vals = [opt(k) for k in ("ax", "ay", "az", "gx", "gy", "gz")]
    imu = tuple(v or 0.0 for v in imu_vals) if any(v is not None for v in imu_vals) else None

    epoch = opt("epoch_ms")
    return Sample(
        t_ms=int(t_ms),
        lat=lat,
        lon=lon,
        epoch_ms=int(epoch) if epoch is not None else None,
        speed_kmh=opt("speed_kmh") or 0.0,
        heading=opt("heading") or 0.0,
        lean=opt("lean"),
        pitch=opt("pitch"),
        sats=int(opt("sats") or 0),
        fix=int(opt("fix") or 0),
        temp=opt("temp"),
        alt=opt("alt"),
        mag=opt("mag"),
        imu=imu,  # type: ignore[arg-type]
    )


def read_samples(path: str) -> list[Sample]:
    """Parse one CSV file into Samples. Returns [] for an empty/headerless file.

    The header is matched by *name* (see schema.build_column_map), so the same
    code reads any firmware column layout. A row whose first cell repeats the
    header (a mid-file reboot re-wrote it) is skipped.
    """
    with open(path, newline="", errors="replace") as f:
        reader = csv.reader(f)
        header = next(reader, None)
        if header is None:
            return []
        try:
            col_map = build_column_map(header)
        except ValueError:
            return []  # not a telemetry CSV / unreadable header

        header_first = header[0].strip().lower()
        out: list[Sample] = []
        for row in reader:
            if not row or row[0].strip().lower() == header_first:
                continue
            sample = _row_to_sample(row, col_map)
            if sample is not None:
                out.append(sample)
        return out


def sort_by_time(samples: Iterable[Sample]) -> list[Sample]:
    """Order samples by boot-relative t_ms (the always-trustworthy clock)."""
    return sorted(samples, key=lambda s: s.t_ms)
