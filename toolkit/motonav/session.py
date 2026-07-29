"""Group consecutive ride files into *sessions* — one real-world outing.

On the SD card a single ride is split across many `RIDE_nnn` files: the rider
stops for fuel or chai, switches the bike off, and the next power-up opens a new
file. Those belong together. This groups consecutive rides into a session when
the break between them is short.

**Time is the right signal, not distance** — a 20-minute chai stop and an
overnight park can happen at the exact same spot, so only the wall-clock tells
them apart. We group by the `epoch_ms` gap between one ride's last fix and the
next's first fix (default: <= 2 hours == same session).

When the wall-clock is unreliable (no RTC, or a dead backup cell re-seeding the
clock — the gap goes backwards or is absent), we fall back to spatial
continuity: a new file that starts where the last one ended is a continuation.
That fallback can't tell a long break from a short one, so sessions built that
way are flagged `time_reliable = False` and the report says so.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from . import geo
from .segment import Ride

SESSION_GAP_HOURS = 2.0
SAME_PLACE_KM = 1.5
_CLOCK_BACKSTEP_MS = 60_000  # tolerate 1 min of clock jitter before calling it a reset

Point = tuple[float, float]


@dataclass(slots=True)
class Session:
    name: str
    rides: list[Ride]
    breaks_min: list[Optional[float]]  # wall-clock break before each ride after the first
    time_reliable: bool                # False if any boundary fell back to spatial


def _epoch_span(ride: Ride) -> Optional[tuple[int, int]]:
    eps = [s.epoch_ms for s in ride.samples if s.has_epoch]
    return (min(eps), max(eps)) if eps else None


def _endpoints(ride: Ride) -> tuple[Optional[Point], Optional[Point]]:
    track = geo.fixed_track(ride.samples)
    if not track:
        return None, None
    return (track[0].lat, track[0].lon), (track[-1].lat, track[-1].lon)


def _same_place(a: Optional[Point], b: Optional[Point], km: float) -> bool:
    # Unknown position can't disprove continuity — merge conservatively so a
    # brief no-fix boot mid-outing doesn't split the session.
    if a is None or b is None:
        return True
    return geo.haversine_km(a[0], a[1], b[0], b[1]) <= km


class _Group:
    __slots__ = ("rides", "breaks", "reliable", "end_epoch", "end_pt")

    def __init__(self, ride: Ride, span, end_pt) -> None:
        self.rides = [ride]
        self.breaks: list[Optional[float]] = []
        self.reliable = span is not None
        self.end_epoch = span[1] if span else None
        self.end_pt = end_pt


def group_sessions(rides: list[Ride], gap_hours: float = SESSION_GAP_HOURS,
                   same_place_km: float = SAME_PLACE_KM) -> list[Session]:
    """Group ordered rides into sessions (see module docstring)."""
    gap_ms = gap_hours * 3_600_000
    groups: list[_Group] = []

    for ride in rides:
        span = _epoch_span(ride)
        start_pt, end_pt = _endpoints(ride)
        if not groups:
            groups.append(_Group(ride, span, end_pt))
            continue

        g = groups[-1]
        brk: Optional[float] = None
        used_clock = False
        if span is not None and g.end_epoch is not None:
            dt = span[0] - g.end_epoch
            if -_CLOCK_BACKSTEP_MS <= dt <= gap_ms:
                merge, brk, used_clock = True, max(0.0, dt) / 60000.0, True
            elif dt > gap_ms:
                merge, used_clock = False, True          # a real, long break
            else:
                merge = _same_place(g.end_pt, start_pt, same_place_km)  # clock reset
        else:
            merge = _same_place(g.end_pt, start_pt, same_place_km)

        if merge:
            g.rides.append(ride)
            g.breaks.append(brk)
            if not used_clock:
                g.reliable = False
            if span is not None:
                g.end_epoch = span[1]
            if end_pt is not None:
                g.end_pt = end_pt
        else:
            groups.append(_Group(ride, span, end_pt))

    return [
        Session(name=f"Session {i + 1}", rides=g.rides,
                breaks_min=g.breaks, time_reliable=g.reliable)
        for i, g in enumerate(groups)
    ]
