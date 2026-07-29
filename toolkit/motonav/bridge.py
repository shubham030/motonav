"""Route-completion: road-route the untracked gaps so a report reads as one
continuous ride instead of disconnected fragments.

The GPS drops out on cold-start, in tunnels, and across power cycles, so the
logged fixes alone leave holes — and drawing straight through them puts ugly
chords across the map. Here we split the track at those holes and (opt-in)
road-route each hole with a routing engine (OSRM by default), drawing the
bridge dashed and counting its distance separately from the logged distance.

Routing is opt-in (it needs network) and cached to disk, so re-runs are instant
and offline. Any routing failure falls back to a straight line — a report
always renders.
"""
from __future__ import annotations

import json
import os
import urllib.request
from dataclasses import dataclass
from typing import Callable, Optional

from .geo import haversine_km
from .schema import Sample

DEFAULT_OSRM = "https://router.project-osrm.org"

Point = tuple[float, float]  # (lat, lon)
# (km, polyline points, is_ferry, minutes) or None when routing failed.
RouteResult = Optional[tuple[float, list[Point], bool, float]]
Router = Callable[[Point, Point], RouteResult]


@dataclass(slots=True)
class Bridge:
    frm: Point
    to: Point
    pts: list[Point]
    km: float
    minutes: float
    kind: str  # "road" | "ferry" | "straight"


@dataclass(slots=True)
class Route:
    segments: list[list[Sample]]  # solid logged pieces, split at gaps
    bridges: list[Bridge]         # dashed connectors (empty unless routed)
    logged_km: float
    bridged_km: float


def straight_line(a: Point, b: Point, cruise_kmh: float = 35.0) -> RouteResult:
    d = haversine_km(a[0], a[1], b[0], b[1])
    return d, [a, b], False, (d / cruise_kmh * 60.0 if cruise_kmh else 0.0)


class OsrmRouter:
    """Callable OSRM client with a JSON disk cache. Any network/parse error is
    swallowed and reported as None so the caller can fall back to a straight
    line — route completion must never crash a report."""

    def __init__(self, server: str = DEFAULT_OSRM, cache_path: Optional[str] = None,
                 timeout: float = 25.0, retries: int = 2) -> None:
        self.server = server.rstrip("/")
        self.cache_path = cache_path
        self.timeout = timeout
        self.retries = retries
        self.cache: dict[str, object] = {}
        self.network_calls = 0
        if cache_path and os.path.exists(cache_path):
            try:
                with open(cache_path) as f:
                    self.cache = json.load(f)
            except (ValueError, OSError):
                self.cache = {}

    @staticmethod
    def _key(a: Point, b: Point) -> str:
        return f"{a[0]:.4f},{a[1]:.4f};{b[0]:.4f},{b[1]:.4f}"

    def __call__(self, a: Point, b: Point) -> RouteResult:
        key = self._key(a, b)
        if key in self.cache:
            cached = self.cache[key]
            if cached is None:
                return None
            km, pts, ferry, mins = cached  # type: ignore[misc]
            return km, [tuple(p) for p in pts], ferry, mins
        res = self._query(a, b)
        self.cache[key] = None if res is None else [res[0], res[1], res[2], res[3]]
        return res

    def _query(self, a: Point, b: Point) -> RouteResult:
        url = (f"{self.server}/route/v1/driving/"
               f"{a[1]:.5f},{a[0]:.5f};{b[1]:.5f},{b[0]:.5f}"
               "?overview=full&geometries=geojson&steps=true")
        for _ in range(self.retries):
            try:
                self.network_calls += 1
                with urllib.request.urlopen(url, timeout=self.timeout) as r:
                    d = json.load(r)
            except Exception:  # network, timeout, JSON — all fall back
                continue
            if d.get("code") == "Ok" and d.get("routes"):
                rt = d["routes"][0]
                ferry = any(s.get("mode") == "ferry"
                            for leg in rt.get("legs", []) for s in leg.get("steps", []))
                pts = [(c[1], c[0]) for c in rt["geometry"]["coordinates"]]
                return rt["distance"] / 1000.0, pts, ferry, rt.get("duration", 0) / 60.0
        return None

    def save(self) -> None:
        if not self.cache_path:
            return
        try:
            with open(self.cache_path, "w") as f:
                json.dump(self.cache, f)
        except OSError:
            pass


def plan_route(tracks: list[list[Sample]], router: Optional[Router] = None,
               gap_km: float = 0.25, bridge_max_km: float = 15.0) -> Route:
    """Split ordered per-ride fixed tracks into continuous solid segments and,
    when a `router` is given, road-route the gaps between them.

    A step under `gap_km` is normal riding (stays in the current segment); a
    step from `gap_km` up to `bridge_max_km` is a dropout to bridge; a step
    beyond `bridge_max_km` is treated as a separate journey (segment break, no
    bridge) so unrelated rides in one dump aren't joined by a fake line.
    """
    flat = [s for t in tracks for s in t]
    if not flat:
        return Route([], [], 0.0, 0.0)

    segments: list[list[Sample]] = []
    bridges: list[Bridge] = []
    cur: list[Sample] = [flat[0]]
    logged = bridged = 0.0

    def close_segment() -> None:
        if len(cur) >= 2:
            segments.append(list(cur))

    for a, b in zip(flat, flat[1:]):
        d = haversine_km(a.lat, a.lon, b.lat, b.lon)
        if d <= gap_km:
            cur.append(b)
            logged += d
            continue
        close_segment()
        if d <= bridge_max_km and router is not None:
            pa, pb = (a.lat, a.lon), (b.lat, b.lon)
            res = router(pa, pb)
            if res is None:
                km, pts, ferry, mins = straight_line(pa, pb)
                kind = "straight"
            else:
                km, pts, ferry, mins = res
                kind = "ferry" if ferry else "road"
            bridges.append(Bridge(pa, pb, pts, km, mins, kind))
            bridged += km
        cur = [b]
    close_segment()
    return Route(segments, bridges, round(logged, 2), round(bridged, 2))


def close_loop(route: Route, router: Optional[Router] = None, min_km: float = 0.1) -> Route:
    """Close a round trip: connect the last fix back to the first.

    On a there-and-back ride the GPS misses the departure (cold-start before
    lock) and the return (home before the next lock / power-off), so the logged
    track is an open arc. When the rider confirms it was a round trip, this
    routes the last fix back to the first — approximating both missing legs
    through the shared start/end — and counts it as bridged distance. Unlike
    `plan_route`, it ignores any max-gap cap: the rider asserted it's a loop.

    Mutates and returns `route`. A no-op when the ends are already together
    (<= `min_km`) or there is no track.
    """
    if not route.segments:
        return route
    last = route.segments[-1][-1]
    first = route.segments[0][0]
    a, b = (last.lat, last.lon), (first.lat, first.lon)
    if haversine_km(a[0], a[1], b[0], b[1]) <= min_km:
        return route

    res = router(a, b) if router is not None else None
    if res is None:
        km, pts, ferry, mins = straight_line(a, b)
        kind = "straight"
    else:
        km, pts, ferry, mins = res
        kind = "ferry" if ferry else "road"
    route.bridges.append(Bridge(a, b, pts, km, mins, kind))
    route.bridged_km = round(route.bridged_km + km, 2)
    return route
