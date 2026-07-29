"""MotoNav toolkit — parse motorbike/bicycle telemetry logs into ride reports.

Reads the CSVs written by the MotoNav ESP32-C3 tracker (or any log with a
compatible header) and produces accurate, data-driven ride statistics and
self-contained reports. Works on any dump — no per-ride configuration.

    from motonav import discover_rides, summarize
    rides = discover_rides("/path/to/sd-card")
    for r in rides:
        print(summarize(r.name, r.samples))
"""
from __future__ import annotations

from .bridge import Bridge, OsrmRouter, Route, close_loop, plan_route
from .detect import Corner, Motion, corners, mount_bias, motion
from .geo import fixed_track, haversine_km, track_distance_km
from .load import read_samples
from .schema import Sample
from .segment import Ride, discover_rides
from .session import Session, group_sessions
from .stats import RideStats, summarize

__version__ = "1.2.0"

__all__ = [
    "Sample", "Ride", "RideStats", "Session", "Corner", "Motion",
    "Bridge", "Route", "OsrmRouter", "plan_route", "close_loop",
    "read_samples", "discover_rides", "summarize", "group_sessions",
    "fixed_track", "haversine_km", "track_distance_km",
    "corners", "mount_bias", "motion",
]
