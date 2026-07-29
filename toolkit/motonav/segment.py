"""Discover rides from a folder of logs — no hardcoded ride numbers.

The old per-dump scripts each hand-listed the exact `RIDE_nnn` files that made
up a trip (`"segs": [393, 399, 400, ...]`). That is unrepeatable: it only works
for one SD card. Here we *discover* rides from whatever is on disk:

- one CSV file == one ride session (the firmware opens a fresh file per boot);
- files are ordered by the boot counter in their name (`ride_42.csv`), which is
  monotonic even when the wall clock is not (see Sample.has_epoch);
- a single file that concatenates several boots (t_ms jumps backwards) is split
  into its constituent sessions.
"""
from __future__ import annotations

import glob
import os
import re
from dataclasses import dataclass

from .load import read_samples, sort_by_time
from .schema import Sample

_RIDE_FILE = re.compile(r"\.csv$", re.IGNORECASE)
_INDEX = re.compile(r"(\d+)")


@dataclass(slots=True)
class Ride:
    """One discovered ride session."""

    name: str            # e.g. "ride_42" — display + ordering label
    index: int           # boot counter parsed from the filename (-1 if none)
    source: str          # originating file path
    samples: list[Sample]


def _index_of(path: str) -> int:
    m = _INDEX.search(os.path.basename(path))
    return int(m.group(1)) if m else -1


def find_log_files(root: str) -> list[str]:
    """All telemetry CSVs under `root` (recursively), ordered by boot counter.

    Ordering by the filename counter — not mtime and not wall clock — is what
    makes trips reconstruct correctly on hardware with an unreliable RTC.
    """
    if os.path.isfile(root):
        return [root] if _RIDE_FILE.search(root) else []
    hits = [
        p for p in glob.glob(os.path.join(root, "**", "*"), recursive=True)
        if os.path.isfile(p) and _RIDE_FILE.search(p)
    ]
    return sorted(hits, key=lambda p: (_index_of(p), os.path.basename(p)))


def split_on_boot_resets(samples: list[Sample], back_ms: int = 5_000) -> list[list[Sample]]:
    """Split a stream where `t_ms` drops by more than `back_ms` (a reboot).

    Small backward jitter (out-of-order buffered rows) is tolerated; a genuine
    reset — millis() restarting near zero — starts a new session. Samples are
    sorted within each session but sessions preserve encounter order.
    """
    if not samples:
        return []
    sessions: list[list[Sample]] = [[samples[0]]]
    for prev, cur in zip(samples, samples[1:]):
        if cur.t_ms < prev.t_ms - back_ms:
            sessions.append([])
        sessions[-1].append(cur)
    return [sort_by_time(s) for s in sessions]


def discover_rides(root: str, min_samples: int = 10) -> list[Ride]:
    """Load and segment every log under `root` into ordered Rides.

    A file that turns out to hold several boots becomes several Rides
    (`ride_42`, `ride_42b`, ...). Rides shorter than `min_samples` are dropped
    as noise (a boot that never really recorded).
    """
    rides: list[Ride] = []
    for path in find_log_files(root):
        samples = read_samples(path)
        if not samples:
            continue
        stem = re.sub(_RIDE_FILE, "", os.path.basename(path))
        base_index = _index_of(path)
        for i, session in enumerate(split_on_boot_resets(samples)):
            if len(session) < min_samples:
                continue
            suffix = "" if i == 0 else chr(ord("b") + i - 1)
            rides.append(Ride(
                name=f"{stem}{suffix}",
                index=base_index,
                source=path,
                samples=session,
            ))
    return rides
