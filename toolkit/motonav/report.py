"""Render discovered rides into a Markdown summary and a rich, interactive,
self-contained HTML dashboard. The HTML embeds its data and draws with canvas —
no external requests at view time, no build step — so a report is one portable
file. With the opt-in `--basemap`, real CARTO-dark tiles are fetched once and
**baked in** as data URIs (see basemap.py), so even then the report makes no
runtime requests; without it the map is an abstract dark canvas.

The primary unit is a **session** (see session.py): consecutive ride files that
form one outing, combined. Route completion (bridge.py) runs within a session.
The map is switchable — colour by speed, lean, surface, or GPS fix quality —
and rough/off-road stretches are detected from the IMU and broken out.
"""
from __future__ import annotations

import json
import math
from typing import Optional

from . import detect, geo
from .bridge import Route
from .segment import Ride
from .session import Session
from .stats import RideStats

View = tuple[Session, Route, list[RideStats]]

_LEAN_BUCKETS = ((0, 10), (10, 20), (20, 30), (30, 90))

# Physical ceiling for longitudinal g on a street two-wheeler over consumer GPS.
# Anything past this is a speed glitch (a regained fix), not braking/accel.
_G_SANE = 0.75


def _fmt_hms(seconds: float) -> str:
    seconds = int(seconds)
    h, rem = divmod(seconds, 3600)
    m, s = divmod(rem, 60)
    return f"{h}:{m:02d}:{s:02d}" if h else f"{m}:{s:02d}"


def _thin(series: list, n: int = 700) -> list:
    if len(series) <= n:
        return series
    step = len(series) / n
    out = [series[int(i * step)] for i in range(n)]
    if out[-1] != series[-1]:
        out.append(series[-1])
    return out


def _pairs(views: list[View]) -> list[tuple[Ride, RideStats]]:
    return [(ride, st) for sess, _, rs in views for ride, st in zip(sess.rides, rs)]


def _session_row(sess: Session, route: Route, rs: list[RideStats]) -> dict:
    breaks = [b for b in sess.breaks_min if b is not None]
    return {
        "name": sess.name, "files": len(sess.rides), "breaks": len(sess.rides) - 1,
        "breakMin": round(sum(breaks)) if breaks else None,
        "km": round(route.logged_km + route.bridged_km, 1),
        "loggedKm": route.logged_km, "bridgedKm": route.bridged_km,
        "movingS": sum(s.moving_s for s in rs), "stops": sum(s.stops for s in rs),
        "topKmh": max((s.top_speed_kmh for s in rs), default=0.0),
        "maxLean": max((s.max_lean_deg for s in rs), default=0.0),
        "corners": sum(s.corner_count for s in rs),
        "cornersL": sum(s.corners_left for s in rs),
        "cornersR": sum(s.corners_right for s in rs),
        "gaps": len(route.bridges), "timeReliable": sess.time_reliable,
    }


# --------------------------------------------------------------------------- #
# Markdown                                                                     #
# --------------------------------------------------------------------------- #
def render_markdown(views: list[View], title: str = "MotoNav ride report") -> str:
    rows = [_session_row(s, r, rs) for s, r, rs in views]
    all_rs = [s for _, _, rs in views for s in rs]
    surfaces = _surfaces(views)
    total_km = round(sum(r["km"] for r in rows), 1)
    files = sum(r["files"] for r in rows)
    moving = sum(r["movingS"] for r in rows)
    corners = sum(r["corners"] for r in rows)
    max_lean = max((r["maxLean"] for r in rows), default=0.0)
    top = max((r["topKmh"] for r in rows), default=0.0)
    offroad = round(sum(s["km"] for s in surfaces if s["kind"] == "offroad"), 1)

    lines = [f"# {title}", "",
             f"**{len(rows)} session(s) from {files} ride files · {total_km} km · "
             f"{_fmt_hms(moving)} moving · {corners} corners · {max_lean:.0f}° "
             f"deepest lean · {top:.0f} km/h top**"
             + (f"  \n_{offroad} km off-road detected_" if offroad else ""), "",
             "| Session | Files | Breaks | km | Moving | Top km/h | Max lean | Corners |",
             "|---------|------:|-------:|----:|--------|---------:|---------:|--------:|"]
    for r in rows:
        brk = f"{r['breaks']}" + (f" ({r['breakMin']}m)" if r["breakMin"] else "")
        lines.append(f"| {r['name']} | {r['files']} | {brk} | {r['km']} | "
                     f"{_fmt_hms(r['movingS'])} | {r['topKmh']:.0f} | "
                     f"{r['maxLean']:.0f}° | {r['corners']} |")

    warned = {w for s in all_rs for w in s.warnings}
    if any(not r["timeReliable"] for r in rows):
        warned.add("some sessions were grouped by location, not time (no reliable "
                   "clock) — fix the RTC for time-accurate grouping")
    if warned:
        lines += ["", "## Caveats", *(f"- {w}" for w in sorted(warned))]
    return "\n".join(lines) + "\n"


# --------------------------------------------------------------------------- #
# HTML payload                                                                 #
# --------------------------------------------------------------------------- #
def _map_layers(route: Route, seg_budget: int = 4000, bridge_cap: int = 200) -> list[dict]:
    """Map polylines, thinned. Each solid point carries every channel the map
    can colour by: [lat, lon, speed, |lean|, roughness, sats]. A long trip logs
    hundreds of thousands of fixes; a few thousand draw identically."""
    lengths = [len(s) for s in route.segments]
    total = sum(lengths) or 1
    layers: list[dict] = []
    for seg, ln in zip(route.segments, lengths):
        rough = detect.smooth(detect.roughness_series(seg))
        pts = [[round(s.lat, 5), round(s.lon, 5), round(s.speed_kmh, 1),
                round(abs(s.lean), 1) if s.lean is not None else 0.0,
                round(rg, 3), s.sats] for s, rg in zip(seg, rough)]
        layers.append({"t": "seg", "pts": _thin(pts, max(2, round(ln * seg_budget / total)))})
    for b in route.bridges:
        pts = [[round(p[0], 5), round(p[1], 5)] for p in b.pts]
        layers.append({"t": "bridge", "kind": b.kind, "pts": _thin(pts, bridge_cap)})
    return layers


def _roughness_thresholds(views: list[View]) -> tuple[float, float]:
    all_rough = [r for _, route, _ in views for seg in route.segments
                 for r in detect.roughness_series(seg)]
    return detect.surface_thresholds(all_rough) if all_rough else (0.2, 0.4)


def _surfaces(views: list[View], min_km: float = 0.15,
              thresholds: Optional[tuple[float, float]] = None) -> list[dict]:
    """Rough / off-road stretches across the whole route. Detected on each
    session's CONTINUOUS fixed track (not per file) so a dirt road the GPS
    blipped through — think a there-and-back to a viewpoint — stays whole and
    both directions are counted. Classified against whole-trip thresholds."""
    rough_t, offroad_t = thresholds or _roughness_thresholds(views)
    out: list[dict] = []
    offset = 0.0
    for _, route, _ in views:
        track = [s for seg in route.segments for s in seg]
        for sec in detect.surface_sections(track, min_km=min_km,
                                           rough_t=rough_t, offroad_t=offroad_t):
            out.append({"kind": sec.kind, "km": sec.km, "peakG": sec.peak_g,
                        "atKm": round(sec.at_km + offset, 1),
                        "frm": list(sec.frm), "to": list(sec.to)})
        offset += geo.track_distance_km(track)
    return sorted(out, key=lambda s: -s["km"])


def _jolts(views: list[View], threshold_g: float = 2.0) -> list[dict]:
    """Hard jolts (2 g+) across the whole route, worst-first."""
    out: list[dict] = []
    offset = 0.0
    for _, route, _ in views:
        track = [s for seg in route.segments for s in seg]
        for e in detect.jolt_events(track, threshold_g=threshold_g):
            out.append({"g": e.peak_g, "atKm": round(e.at_km + offset, 1),
                        "kmh": e.speed_kmh, "lat": e.lat, "lon": e.lon})
        offset += geo.track_distance_km(track)
    return sorted(out, key=lambda j: -j["g"])


def _series(pairs: list[tuple[Ride, RideStats]]) -> dict:
    lean, speed, elev = [], [], []
    offset = 0.0
    for ride, st in pairs:
        track = geo.fixed_track(ride.samples)
        cum, prev = 0.0, None
        for s in track:
            if prev is not None:
                cum += geo.haversine_km(prev.lat, prev.lon, s.lat, s.lon)
            x = round(offset + cum, 3)
            if s.lean is not None:
                lean.append([x, round(abs(s.lean - st.mount_bias_deg), 1)])
            speed.append([x, round(s.speed_kmh, 1)])
            if s.alt is not None:
                elev.append([x, round(s.alt, 1)])
            prev = s
        offset += st.distance_km
    return {"lean": _thin(lean), "speed": _thin(speed), "elev": _thin(elev)}


def _lean_distribution(pairs: list[tuple[Ride, RideStats]]) -> dict:
    left = [0.0] * len(_LEAN_BUCKETS)
    right = [0.0] * len(_LEAN_BUCKETS)
    for ride, st in pairs:
        dts = detect.sample_dts(ride.samples)
        for s, dt in zip(ride.samples, dts):
            if s.lean is None:
                continue
            v = s.lean - st.mount_bias_deg
            if abs(v) >= 90:
                continue
            for i, (lo, hi) in enumerate(_LEAN_BUCKETS):
                if lo <= abs(v) < hi:
                    (right if v > 0 else left)[i] += dt
                    break
    return {"labels": ["0–10°", "10–20°", "20–30°", "30°+"],
            "left": [round(x) for x in left], "right": [round(x) for x in right]}


def _csmooth(a: list[float], w: int = 5) -> list[float]:
    """Centered moving average via prefix sums (O(n)); kills single-sample IMU
    spikes so a pothole doesn't masquerade as a hard corner."""
    n = len(a)
    if n == 0:
        return a
    half = w // 2
    ps = [0.0] * (n + 1)
    for i, v in enumerate(a):
        ps[i + 1] = ps[i] + v
    out = [0.0] * n
    for i in range(n):
        lo, hi = max(0, i - half), min(n, i + half + 1)
        out[i] = (ps[hi] - ps[lo]) / (hi - lo)
    return out


def _rmax(vals: list[float], pct: float = 0.995) -> float:
    """A robust peak: the `pct` percentile, not the raw max — one glitch sample
    shouldn't set the record (same idea as the top-speed percentile)."""
    v = sorted(vals)
    if not v:
        return 0.0
    if len(v) < 20:
        return round(v[-1], 2)
    return round(v[min(len(v) - 1, int(len(v) * pct))], 2)


def _best_launch(t: list[float], spd: list[float], target: float,
                 low: float = 6.0) -> Optional[float]:
    """Quickest observed time from a near-stop (<= `low` km/h) up to `target`.
    Only genuine launches count — a roll-on from cruising speed has no recent
    low point, so it's ignored."""
    best: Optional[float] = None
    start: Optional[float] = None
    for i in range(len(spd)):
        if spd[i] <= low:
            start = t[i]
        elif start is not None and spd[i] >= target:
            dt = t[i] - start
            if best is None or dt < best:
                best = dt
            start = None
    return best


def _dynamics(pairs: list[tuple[Ride, RideStats]]) -> dict:
    """Ride *dynamics* the raw IMU + GPS make possible but a phone GPS can't:
    peak cornering / braking / acceleration g, lean asymmetry, flick rate,
    launch times, and the (lateral, longitudinal) g scatter for a friction
    circle. Longitudinal g comes from the GPS speed derivative (unambiguous
    sign: +accel, -brake); lateral g from the LEAN ANGLE, not a_y — in a
    balanced corner the bike-frame accelerometer reads ~0 lateral (that is
    *why* you lean), so the real earth-frame load is g*tan(lean). Peaks are
    robust percentiles, so a single spike can't set a record."""
    brake_all: list[float] = []
    accel_all: list[float] = []
    flick_all: list[float] = []
    gg: list[list[float]] = []
    lean_left = lean_right = 0.0
    zero60: Optional[float] = None
    zero100: Optional[float] = None
    has_imu = False

    for ride, st in pairs:
        s = ride.samples
        n = len(s)
        if n < 8:
            continue
        if not has_imu and any(x.imu is not None for x in s):
            has_imu = True
        t = [x.t_ms / 1000.0 for x in s]
        spd = [x.speed_kmh for x in s]
        leans = [x.lean for x in s]
        bias = st.mount_bias_deg

        # longitudinal g from the GPS speed derivative, centered over ~1 s (that
        # window IS the smoothing). The _G_SANE clamp below drops consumer-GPS
        # speed glitches (a regained lock jumps 0->40 and fakes a huge spike).
        long_g = [0.0] * n
        for i in range(n):
            a, b = max(0, i - 5), min(n - 1, i + 5)
            dt = t[b] - t[a]
            if dt > 0.3:
                long_g[i] = (spd[b] - spd[a]) / 3.6 / dt / 9.81

        # lateral g from lean: g*tan(de-biased lean), lightly smoothed
        lat_signed: Optional[list[float]] = None
        if any(v is not None for v in leans):
            def _latg(v: Optional[float]) -> float:
                if v is None:
                    return 0.0
                d = v - bias
                if abs(d) >= 60:   # clamp sensor spikes; tan explodes near 90°
                    return 0.0
                return math.tan(math.radians(d))

            lat_signed = _csmooth([_latg(v) for v in leans], 5)

        for g in long_g:
            if abs(g) > _G_SANE:       # skip GPS glitches, not real riding
                continue
            if g < 0:
                brake_all.append(-g)
            elif g > 0:
                accel_all.append(g)

        # downsampled scatter for the friction circle
        if lat_signed is not None:
            step = max(1, n // max(40, 2200 // max(1, len(pairs))))
            for i in range(0, n, step):
                gy = max(-_G_SANE, min(_G_SANE, long_g[i]))
                gg.append([round(lat_signed[i], 2), round(gy, 2), round(spd[i])])

        # flick rate: |d(lean)/dt|, deg/s
        for i in range(1, n):
            if leans[i] is None or leans[i - 1] is None:
                continue
            dt = t[i] - t[i - 1]
            if 0 < dt < 1:
                flick_all.append(abs(leans[i] - leans[i - 1]) / dt)

        # lean asymmetry — de-biased peak each side
        for v in leans:
            if v is None:
                continue
            d = v - bias
            if abs(d) >= 70:
                continue
            lean_right = max(lean_right, d)
            lean_left = max(lean_left, -d)

        # quickest launches
        b60 = _best_launch(t, spd, 60.0)
        if b60 is not None:
            zero60 = b60 if zero60 is None else min(zero60, b60)
        b100 = _best_launch(t, spd, 100.0)
        if b100 is not None:
            zero100 = b100 if zero100 is None else min(zero100, b100)

    return {
        "hasImu": has_imu,
        "brakeG": _rmax(brake_all, 0.999) if brake_all else None,
        "accelG": _rmax(accel_all, 0.999) if accel_all else None,
        "flick": round(_rmax(flick_all, 0.999)) if flick_all else None,
        "leanLeft": round(lean_left) if lean_left else None,
        "leanRight": round(lean_right) if lean_right else None,
        # only genuine launches — a long crawl to speed isn't a "0-100 pull"
        "zero60": round(zero60, 1) if zero60 and 2 < zero60 < 13 else None,
        "zero100": round(zero100, 1) if zero100 and 4 < zero100 < 20 else None,
        # the friction circle is a real-accelerometer feature; a GPS-only log
        # (e.g. a bike computer with route-derived lean) doesn't earn one.
        "gg": _thin(gg, 2200) if (gg and has_imu) else [],
    }


def _highlights(rows: list[dict]) -> list[dict]:
    ridden = [r for r in rows if r["km"] > 0.5]
    if not ridden:
        return []
    longest = max(ridden, key=lambda r: r["km"])
    fastest = max(ridden, key=lambda r: r["topKmh"])
    deepest = max(ridden, key=lambda r: r["maxLean"])
    twisty = max(ridden, key=lambda r: r["corners"] / max(r["km"], 0.1))
    return [
        {"label": "Longest", "ride": longest["name"], "value": f"{longest['km']:.0f} km"},
        {"label": "Fastest", "ride": fastest["name"], "value": f"{fastest['topKmh']:.0f} km/h"},
        {"label": "Deepest lean", "ride": deepest["name"], "value": f"{deepest['maxLean']:.0f}°"},
        {"label": "Twistiest", "ride": twisty["name"],
         "value": f"{twisty['corners'] / max(twisty['km'], 0.1):.0f} corners/km"},
    ]


def _totals(rows: list[dict], all_rs: list[RideStats], surfaces: list[dict],
            jolt_count: int = 0) -> dict:
    gains = [s.alt_gain_m for s in all_rs if s.alt_gain_m]
    temps = [t for s in all_rs if s.temp_c for t in s.temp_c]
    return {
        "joltCount": jolt_count,
        "sessions": len(rows), "files": sum(r["files"] for r in rows),
        "loggedKm": round(sum(r["loggedKm"] for r in rows), 1),
        "bridgedKm": round(sum(r["bridgedKm"] for r in rows), 1),
        "totalKm": round(sum(r["km"] for r in rows), 1),
        "movingS": sum(r["movingS"] for r in rows),
        "corners": sum(r["corners"] for r in rows),
        "stops": sum(r["stops"] for r in rows),
        "maxLean": max((r["maxLean"] for r in rows), default=0.0),
        "topKmh": max((r["topKmh"] for r in rows), default=0.0),
        "farKm": max((s.farthest_km for s in all_rs), default=0.0),
        "gaps": sum(r["gaps"] for r in rows),
        "offroadKm": round(sum(s["km"] for s in surfaces if s["kind"] == "offroad"), 1),
        "roughKm": round(sum(s["km"] for s in surfaces if s["kind"] == "rough"), 1),
        "altGain": round(sum(gains)) if gains else None,
        "tempLo": round(min(temps)) if temps else None,
        "tempHi": round(max(temps)) if temps else None,
    }


def render_html(views: list[View], title: str = "MotoNav ride report",
                accent: str = "#c5f542", basemap: Optional[dict] = None) -> str:
    rows = [_session_row(s, r, rs) for s, r, rs in views]
    all_rs = [s for _, _, rs in views for s in rs]
    pairs = _pairs(views)
    layers = [l for _, route, _ in views for l in _map_layers(route)]
    speeds = [p[2] for l in layers if l["t"] == "seg" for p in l["pts"]]
    rough_t, offroad_t = _roughness_thresholds(views)
    surfaces = _surfaces(views, thresholds=(rough_t, offroad_t))
    jolts = _jolts(views)

    warnings = sorted({w for s in all_rs for w in s.warnings})
    if any(not r["timeReliable"] for r in rows):
        warnings.append("some sessions grouped by location, not time (no reliable "
                        "clock) — fix the RTC for time-accurate grouping")

    payload = {
        "title": title, "accent": accent,
        "basemap": basemap,
        "totals": _totals(rows, all_rs, surfaces, jolt_count=len(jolts)),
        "map": layers,
        "speedRange": [min(speeds), max(speeds)] if speeds else [0, 1],
        "surfaceThresh": [round(rough_t, 3), round(offroad_t, 3)],
        "surfaces": surfaces[:14],
        "jolts": jolts[:24],
        "series": _series(pairs),
        "leanDist": _lean_distribution(pairs),
        "dynamics": _dynamics(pairs),
        "highlights": _highlights(rows),
        "sessions": rows,
        "segments": [{
            "name": s.name, "km": s.distance_km, "movingS": s.moving_s,
            "stops": s.stops, "topKmh": s.top_speed_kmh, "maxLean": s.max_lean_deg,
            "cornersL": s.corners_left, "cornersR": s.corners_right, "gaps": s.gps_gaps,
        } for s in all_rs if s.distance_km > 0.1],
        "idleBoots": sum(1 for s in all_rs if s.distance_km <= 0.1),
        "warnings": warnings,
    }
    return _HTML.replace("__DATA__", json.dumps(payload))


_HTML = r"""<!doctype html><meta charset="utf-8"><title>MotoNav ride report</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
:root{--bg:#0a0b09;--panel:#141613;--edge:#23261f;--ink:#f2f4ef;--mut:#9aa093}
*{box-sizing:border-box}
body{margin:0;background:radial-gradient(1200px 600px at 50% -10%,#161a12,#0a0b09);color:var(--ink);font:15px/1.5 -apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;padding:26px}
.wrap{max-width:1060px;margin:0 auto}
h1{font-size:30px;letter-spacing:-.02em;margin:0 0 2px}
.sub{color:var(--mut);margin:0 0 12px;font-size:14px}.sub b{color:var(--ink)}
.hero{margin:0 0 22px;color:var(--mut);font-size:14.5px;line-height:1.6;max-width:760px}
.hero .big{font-size:27px;font-weight:800;letter-spacing:-.01em;color:var(--ink);margin-bottom:5px;line-height:1.2}
.ggref{color:var(--mut);font-size:12.5px;line-height:1.65;margin-top:12px;border-top:1px solid var(--edge);padding-top:11px}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(120px,1fr));gap:11px;margin-bottom:16px}
.card{background:var(--panel);border:1px solid var(--edge);border-radius:12px;padding:13px 15px}
.card .k{color:var(--mut);font-size:10.5px;letter-spacing:.11em;text-transform:uppercase}
.card .v{font-size:24px;font-weight:700;margin-top:3px;white-space:nowrap}.card .v small{font-size:12px;color:var(--mut);font-weight:500}
.card.bad .v{color:#ff8a4c}
.card.pop{background:linear-gradient(180deg,#1c2213,#121510);border-color:#3a4528}
.hl{display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:11px;margin-bottom:16px}
.hlc{background:linear-gradient(180deg,#171a13,#111310);border:1px solid var(--edge);border-radius:12px;padding:13px 15px}
.hlc .k{color:var(--mut);font-size:10.5px;letter-spacing:.1em;text-transform:uppercase}
.hlc .v{font-size:19px;font-weight:700;margin-top:5px}.hlc .r{color:var(--mut);font-size:12px;margin-top:2px}
.panel{background:var(--panel);border:1px solid var(--edge);border-radius:14px;padding:16px;margin-bottom:16px}
.panel h2{font-size:12px;letter-spacing:.14em;text-transform:uppercase;color:var(--mut);margin:0 0 12px;display:flex;justify-content:space-between;gap:10px;align-items:center}
.panel h2 .lg{font-weight:500;letter-spacing:0;text-transform:none;font-size:12px;color:var(--mut)}
canvas{width:100%;display:block;border-radius:10px}
.dot{display:inline-block;width:9px;height:9px;border-radius:99px;margin:0 4px 0 10px;vertical-align:middle}
.mapbar{display:flex;align-items:center;gap:10px;margin-bottom:11px;flex-wrap:wrap}
.seg{display:inline-flex;gap:2px;background:#0f110d;border:1px solid var(--edge);border-radius:9px;padding:2px}
.seg button{background:none;border:0;color:var(--mut);font:600 11.5px sans-serif;padding:5px 11px;border-radius:7px;cursor:pointer}
.seg button.on{background:#262b20;color:var(--ink)}
.chk{color:var(--mut);font-size:12px;cursor:pointer;user-select:none;display:inline-flex;align-items:center;gap:5px}
table{width:100%;border-collapse:collapse;font-size:13.5px}
th{text-align:left;color:var(--mut);font-weight:600;font-size:10.5px;letter-spacing:.09em;text-transform:uppercase;padding:8px 9px;border-bottom:1px solid var(--edge)}
td{padding:8px 9px;border-bottom:1px solid #191c17}
.tag{display:inline-block;font-size:9.5px;font-weight:700;letter-spacing:.05em;padding:1px 7px;border-radius:99px}
.tag.rough{background:#ff8a4c22;color:#ff8a4c}.tag.offroad{background:#e5484d22;color:#ff6a6f}
.tag.warn{background:#ffb26b22;color:#ffb26b}
.warn{color:#ffb26b;font-size:12.5px;line-height:1.7;border-left:2px solid #4a3a24;padding-left:12px;margin:0}
details summary{cursor:pointer;color:var(--mut);font-size:12px;letter-spacing:.06em}
</style>
<div class="wrap">
<h1 id="t"></h1><p class="sub" id="s"></p>
<div class="hero" id="hero"></div>
<div class="cards" id="cards"></div>
<div class="hl" id="hl"></div>
<div class="panel" id="ggPanel"><h2>G-force envelope <span class="lg">how hard you cornered, braked &amp; accelerated — the friction circle</span></h2>
 <canvas id="gg" height="360" data-h="360" title="each dot is a moment of the ride · distance from centre = g-force"></canvas>
 <div class="ggref" id="ggref"></div></div>
<div class="panel"><h2>Route</h2>
 <div class="mapbar">
  <span class="seg" id="modes"></span>
  <label class="chk"><input type="checkbox" id="gapchk" checked> gaps</label>
  <label class="chk"><input type="checkbox" id="joltchk" checked> jolts</label>
  <span class="seg zoom"><button id="zout">&minus;</button><button id="zreset">reset</button><button id="zin">+</button></span>
  <span class="lg" id="maplg" style="margin-left:auto"></span>
 </div>
 <canvas id="map" height="460" data-h="460" title="scroll to zoom · drag to pan · double-click to reset"></canvas>
</div>
<div class="panel" id="surfPanel"><h2>Rough roads &amp; off-road <span class="lg" id="surflg"></span></h2>
 <div style="overflow-x:auto"><table><thead><tr><th>Surface</th><th>At</th><th>Length</th><th>Peak jolt</th><th>Location</th></tr></thead><tbody id="surfrows"></tbody></table></div></div>
<div class="panel"><h2>Sessions <span class="lg">ride files combined into outings</span></h2><div style="overflow-x:auto"><table><thead><tr><th>Session</th><th>Files</th><th>Breaks</th><th>km</th><th>Moving</th><th>Top</th><th>Lean</th><th>Corners</th></tr></thead><tbody id="srows"></tbody></table></div></div>
<div class="panel" id="elevPanel"><h2>Elevation (m)</h2><canvas id="elev" height="130" data-h="130"></canvas></div>
<div class="panel"><h2>Lean angle (° absolute, de-biased)</h2><canvas id="lean" height="140" data-h="140"></canvas></div>
<div class="panel"><h2>Speed (km/h)</h2><canvas id="speed" height="140" data-h="140"></canvas></div>
<div class="panel"><h2>Lean distribution <span class="lg">time spent leaning — left vs right</span></h2><canvas id="leandist" height="164" data-h="164"></canvas></div>
<div class="panel"><h2>Segments <span class="lg" id="seglg"></span></h2><details><summary>raw ride files</summary><div style="overflow-x:auto;margin-top:10px"><table><thead><tr><th>File</th><th>km</th><th>Moving</th><th>Stops</th><th>Top</th><th>Lean</th><th>Corners L/R</th><th>Gaps</th></tr></thead><tbody id="rows"></tbody></table></div></details></div>
<div class="panel" id="warnPanel"><h2>Caveats</h2><p class="warn" id="warn"></p></div>
</div>
<script>const D=__DATA__;</script>
<script>
const $=id=>document.getElementById(id),A=D.accent,T=D.totals;
const COOL='#4aa3ff',WARM='#ffa64d',OFFC='#ff5a5f',GAPC='#8a9081',SMOOTHC='#57c98d',AMBER='#f5c518',GREEN='#4fd06a',GREY='#8b93a0';
// Light "paper map" theme for the route canvas (map only — G-G plot & charts stay dark).
const LIGHT=true;
const LP={cool:'#1565c0',mid:'#5a8f00',warm:'#e2650a',off:'#d61f26',grey:'#8b9484',
 smooth:'#2e9e57',amber:'#c08a00',green:'#2e9e46',gap:'#8a8f7d',ink:'#2a2e25'};
document.title=D.title;$('t').textContent=D.title;
const hm=s=>{s=Math.round(s);const h=(s/3600)|0,m=((s%3600)/60)|0;return h?`${h}h ${String(m).padStart(2,'0')}m`:`${m}m`};
const avg=T.movingS>0?(T.totalKm/(T.movingS/3600)):0;
$('s').innerHTML=`<b>${T.sessions}</b> session${T.sessions===1?'':'s'} from <b>${T.files}</b> ride files · <b>${T.totalKm} km</b>`+
 (T.bridgedKm?` (${T.loggedKm} logged + ${T.bridgedKm} road-routed)`:'');

const G=D.dynamics||{};
// wow-factor first: the numbers a phone GPS can never give you lead the board.
const IMU=!!G.hasImu;  // the g-force / lean-dynamics block needs a real accelerometer
// cornering g coheres with the deepest-lean headline: balanced lean ⇒ g = tan(θ)
const cg=(IMU&&T.maxLean>0)?Math.tan(T.maxLean*Math.PI/180):null;
const cards=[['Deepest lean',T.maxLean.toFixed(0)+'°','',0]];
if(cg)cards.push(['Corner g',cg.toFixed(2),'g',2]);
cards.push(['Top speed',T.topKmh.toFixed(0),'km/h',0]);
if(IMU&&G.brakeG>=0.08)cards.push(['Hardest brake',G.brakeG.toFixed(2),'g',2]);
if(IMU&&G.accelG>=0.08)cards.push(['Hardest accel',G.accelG.toFixed(2),'g',2]);
if(IMU&&G.leanLeft!=null&&G.leanRight!=null)cards.push(['Lean L / R',G.leanLeft+'°/'+G.leanRight+'°','',0]);
if(IMU&&G.flick)cards.push(['Fastest flick',G.flick,'°/s',0]);
cards.push(['Corners',T.corners,'',0]);
cards.push(['Total distance',T.totalKm,'km',0],['Moving time',hm(T.movingS),'',0],
 ['Avg moving',avg.toFixed(0),'km/h',0]);
if(T.offroadKm)cards.push(['Off-road',T.offroadKm,'km',1]);
if(T.roughKm)cards.push(['Rough road',T.roughKm,'km',1]);
if(T.joltCount)cards.push(['Hard jolts',T.joltCount,'2g+',1]);
cards.push(['Stops',T.stops,'',0],['Farthest',T.farKm.toFixed(1),'km',0]);
if(T.altGain!=null)cards.push(['Climbed',T.altGain,'m',0]);
if(T.tempLo!=null)cards.push(['Temp',T.tempLo+'–'+T.tempHi,'°C',0]);
$('cards').innerHTML=cards.map(([k,v,u,kind])=>
 `<div class="card${kind===1?' bad':kind===2?' pop':''}"><div class="k">${k}</div><div class="v"${kind===2?` style="color:${A}"`:''}>${v}${u?` <small>${u}</small>`:''}</div></div>`).join('');
const hlx=[...(D.highlights||[])];
if(G.zero100)hlx.splice(Math.min(1,hlx.length),0,{label:'0–100 km/h',value:G.zero100.toFixed(1)+' s',ride:'quickest pull'});
else if(G.zero60)hlx.splice(Math.min(1,hlx.length),0,{label:'0–60 km/h',value:G.zero60.toFixed(1)+' s',ride:'quickest pull'});
$('hl').innerHTML=hlx.map(h=>
 `<div class="hlc"><div class="k">${h.label}</div><div class="v" style="color:${A}">${h.value}</div><div class="r">${h.ride}</div></div>`).join('');

// ---- catchy hero summary (all from the numbers, no LLM) --------------------
(function(){
 const big=[`${T.totalKm} km`,`${T.corners} corners`,`${T.maxLean.toFixed(0)}° of lean`]
  .map(s=>`<span style="color:${A}">${s}</span>`).join(' <span style="color:var(--mut)">·</span> ');
 let tale=(T.files>1?`${T.files} ride files, ${T.sessions} session${T.sessions===1?'':'s'} — `:'')
  +`${hm(T.movingS)} moving, up to <b style="color:var(--ink)">${T.topKmh.toFixed(0)} km/h</b>`;
 if(cg)tale+=` and <b style="color:var(--ink)">${cg.toFixed(2)} g</b> through the bends`;
 tale+='.';
 if(T.offroadKm)tale+=` <b style="color:#ff8a4c">${T.offroadKm} km</b> of it wasn't even tarmac`
  +(T.joltCount?`, and it caught <b style="color:#ff8a4c">${T.joltCount}</b> hard jolts.`:'.');
 else if(T.joltCount)tale+=` <b style="color:#ff8a4c">${T.joltCount}</b> hard jolts logged.`;
 if(T.altGain!=null)tale+=` Climbed <b style="color:var(--ink)">${T.altGain} m</b>.`;
 $('hero').innerHTML=`<div class="big">${big}</div>${tale}`;
})();

function fit(c){const css=+c.dataset.h,r=c.getBoundingClientRect();c.width=r.width*devicePixelRatio;
 c.height=css*devicePixelRatio;const x=c.getContext('2d');x.setTransform(devicePixelRatio,0,0,devicePixelRatio,0,0);return x;}
function clamp(t){return Math.max(0,Math.min(1,t));}
function lerp(a,b,t){a=parseInt(a.slice(1),16);b=parseInt(b.slice(1),16);
 const ar=a>>16,ag=(a>>8)&255,ab=a&255,br=b>>16,bg=(b>>8)&255,bb=b&255;
 return `rgb(${Math.round(ar+(br-ar)*t)},${Math.round(ag+(bg-ag)*t)},${Math.round(ab+(bb-ab)*t)})`;}

// ---- interactive map (pan + zoom) -----------------------------------------
let MODE='speed',GAPS=true,JOLTS=true,VS=1,VTx=0,VTy=0;
const MODES=[['speed','Speed'],['lean','Lean'],['surface','Surface'],['gps','GPS fix']];
const ALLPTS=D.map.flatMap(l=>l.pts);
const BOUNDS=(function(){const la=ALLPTS.map(p=>p[0]),lo=ALLPTS.map(p=>p[1]);
 return ALLPTS.length?{la0:Math.min(...la),la1:Math.max(...la),lo0:Math.min(...lo),lo1:Math.max(...lo)}:null;})();
// optional real-map basemap: tiles are baked into D as data URIs; preload them
// and redraw as each arrives. Absent → the abstract dark map below is used.
const BASE=D.basemap||null,timg={};
if(BASE&&BASE.tiles)BASE.tiles.forEach(t=>{const im=new Image();im.onload=()=>{timg[t.x+'_'+t.y]=im;drawMap();};im.src=t.uri;});

function colorFor(p){
 const P=LIGHT?LP:{cool:COOL,mid:A,warm:WARM,off:OFFC,grey:GREY,smooth:SMOOTHC,amber:AMBER,green:GREEN};
 if(MODE==='lean'){const t=clamp(p[3]/35);return t<.5?lerp(P.grey,P.mid,t*2):lerp(P.mid,P.off,(t-.5)*2);}
 if(MODE==='surface'){const[rt,ot]=D.surfaceThresh;return p[4]>ot?P.off:(p[4]>rt?P.warm:P.smooth);}
 if(MODE==='gps'){const t=clamp((p[5]-4)/8);return t<.5?lerp(P.off,P.amber,t*2):lerp(P.amber,P.green,(t-.5)*2);}
 const[lo,hi]=D.speedRange,t=clamp((p[2]-lo)/((hi-lo)||1));return t<.5?lerp(P.cool,P.mid,t*2):lerp(P.mid,P.warm,(t-.5)*2);
}
function legendHTML(){
 const P=LIGHT?LP:{cool:COOL,mid:A,warm:WARM,off:OFFC,grey:GREY,smooth:SMOOTHC,amber:AMBER,green:GREEN,gap:GAPC};
 let s;
 if(MODE==='lean')s=`upright<i class="dot" style="background:${P.grey}"></i><i class="dot" style="margin:0;background:${P.mid}"></i><i class="dot" style="background:${P.off}"></i>hard lean`+(VS<4?` <span style="color:#6f766a">· zoom for angles</span>`:'');
 else if(MODE==='surface')s=`<i class="dot" style="background:${P.smooth}"></i>smooth<i class="dot" style="background:${P.warm}"></i>rough<i class="dot" style="background:${P.off}"></i>off-road`;
 else if(MODE==='gps')s=`few sats<i class="dot" style="background:${P.off}"></i><i class="dot" style="margin:0;background:${P.amber}"></i><i class="dot" style="background:${P.green}"></i>strong fix`;
 else s=`slow<i class="dot" style="background:${P.cool}"></i><i class="dot" style="margin:0;background:${P.mid}"></i><i class="dot" style="background:${P.warm}"></i>fast`;
 if(GAPS&&T.gaps)s+=`<i class="dot" style="background:${P.gap}"></i>routed gap`;
 if(JOLTS&&D.jolts&&D.jolts.length)s+=`<i class="dot" style="background:${P.off}"></i>hard jolt`;
 return s;
}
function joltColor(g){return g>=3.5?'#ff3b3f':(g>=2.5?OFFC:AMBER);}
function drawMap(){
 const c=$('map'),x=fit(c),W=c.getBoundingClientRect().width,H=+c.dataset.h;
 if(LIGHT){const bg=x.createLinearGradient(0,0,0,H);bg.addColorStop(0,'#f8f9f5');bg.addColorStop(1,'#e9ece2');
  x.fillStyle=bg;x.fillRect(0,0,W,H);x.strokeStyle='#d3d8ca';}
 else{const bg=x.createRadialGradient(W/2,H*0.42,0,W/2,H*0.42,Math.max(W,H)*0.78);
  bg.addColorStop(0,'#171d24');bg.addColorStop(1,'#0b0e12');x.fillStyle=bg;x.fillRect(0,0,W,H);x.strokeStyle='#262c33';}
 x.lineWidth=1;x.strokeRect(.5,.5,W-1,H-1);
 if(!BOUNDS){x.fillStyle='#7c8274';x.font='13px sans-serif';x.fillText('No GPS fixes (IMU-only logs).',16,26);return;}
 // Web-Mercator so real tiles line up under the track (both share the projection)
 const pad=28,merc=la=>{const s=Math.sin(la*Math.PI/180);return 0.5-Math.log((1+s)/(1-s))/(4*Math.PI);};
 const mx0=(BOUNDS.lo0+180)/360,mx1=(BOUNDS.lo1+180)/360,my0=merc(BOUNDS.la1),my1=merc(BOUNDS.la0);
 const mxs=(mx1-mx0)||1e-9,mys=(my1-my0)||1e-9;
 const sc=Math.min((W-2*pad)/mxs,(H-2*pad)/mys);
 const ox=pad+((W-2*pad)-mxs*sc)/2,oy=pad+((H-2*pad)-mys*sc)/2;
 const baseM=(mx,my)=>[ox+(mx-mx0)*sc,oy+(my-my0)*sc];
 const spM=(mx,my)=>{const b=baseM(mx,my);return[b[0]*VS+VTx,b[1]*VS+VTy];};
 const sp=p=>spM((p[1]+180)/360,merc(p[0]));
 x.save();x.beginPath();x.rect(1,1,W-2,H-2);x.clip();
 x.lineJoin='round';x.lineCap='round';
 if(BASE&&BASE.tiles){const n=Math.pow(2,BASE.z);x.imageSmoothingEnabled=true;
  BASE.tiles.forEach(t=>{const im=timg[t.x+'_'+t.y];if(!im)return;
   const p0=spM(t.x/n,t.y/n),p1=spM((t.x+1)/n,(t.y+1)/n);
   x.drawImage(im,p0[0]-.5,p0[1]-.5,(p1[0]-p0[0])+1,(p1[1]-p0[1])+1);});
  x.fillStyle='rgba(10,11,9,0.32)';x.fillRect(1,1,W-2,H-2);}   // darken so the track pops
 D.map.forEach(l=>{if(l.t!=='seg')return;x.beginPath();l.pts.forEach((p,i)=>{const q=sp(p);i?x.lineTo(q[0],q[1]):x.moveTo(q[0],q[1]);});
  x.strokeStyle=LIGHT?'rgba(255,255,255,.85)':'rgba(0,0,0,.55)';x.lineWidth=5.5;x.stroke();});
 D.map.forEach(l=>{
  if(l.t==='bridge'){if(!GAPS)return;x.setLineDash([6,6]);x.beginPath();
   l.pts.forEach((p,i)=>{const q=sp(p);i?x.lineTo(q[0],q[1]):x.moveTo(q[0],q[1]);});
   x.strokeStyle=l.kind==='ferry'?COOL:GAPC;x.lineWidth=2;x.globalAlpha=.8;x.stroke();x.globalAlpha=1;x.setLineDash([]);return;}
  const[rt,ot]=D.surfaceThresh;
  for(let i=1;i<l.pts.length;i++){const q0=sp(l.pts[i-1]),q1=sp(l.pts[i]),p=l.pts[i],col=colorFor(p);let w=3.6;
   if(MODE==='surface'&&p[4]>rt){w=p[4]>ot?7.5:5.2;
    x.globalAlpha=.3;x.strokeStyle=col;x.lineWidth=w+8;x.beginPath();x.moveTo(q0[0],q0[1]);x.lineTo(q1[0],q1[1]);x.stroke();x.globalAlpha=1;}
   x.strokeStyle=col;x.lineWidth=w;x.beginPath();x.moveTo(q0[0],q0[1]);x.lineTo(q1[0],q1[1]);x.stroke();}
 });
 if(JOLTS&&D.jolts)D.jolts.forEach(j=>{const q=sp([j.lat,j.lon]),r=3+Math.min(4.5,(j.g-2)*1.7);
  x.beginPath();x.arc(q[0],q[1],r+2,0,7);x.fillStyle='rgba(0,0,0,.5)';x.fill();
  x.beginPath();x.arc(q[0],q[1],r,0,7);x.globalAlpha=.92;x.fillStyle=joltColor(j.g);x.fill();x.globalAlpha=1;
  x.strokeStyle='#fff';x.lineWidth=1;x.stroke();});
 const segs=D.map.filter(l=>l.t==='seg');
 if(segs.length){const a=segs[0].pts[0],b=segs[segs.length-1].pts.slice(-1)[0];
  const loop=Math.abs(a[0]-b[0])<0.04&&Math.abs(a[1]-b[1])<0.04;
  const mk=(p,col,lbl)=>{const q=sp(p);x.beginPath();x.arc(q[0],q[1],5.5,0,7);x.fillStyle=col;x.fill();
   x.strokeStyle=LIGHT?'#fff':'#0d0f0c';x.lineWidth=2;x.stroke();x.fillStyle=LIGHT?'#20241c':'#e9ece4';x.font='600 11px sans-serif';x.fillText(lbl,q[0]+9,q[1]+4);};
  const sMk=LIGHT?'#20241c':'#fff',eMk=LIGHT?'#2e8a12':A;
  if(loop)mk(a,sMk,'start · end');else{mk(a,sMk,'start');mk(b,eMk,'end');}}
 // Lean mode + zoomed in: label the deepest corners with the actual lean angle.
 if(MODE==='lean'&&VS>=4){
  x.font='700 11px sans-serif';x.textAlign='center';let lx=-1e9,ly=-1e9;
  D.map.forEach(l=>{if(l.t!=='seg')return;const P=l.pts;
   for(let i=2;i<P.length-2;i++){const v=P[i][3];
    if(v<15||!(v>=P[i-1][3]&&v>=P[i+1][3]&&v>=P[i-2][3]&&v>=P[i+2][3]))continue;
    const q=sp(P[i]);if(q[0]<2||q[0]>W-2||q[1]<2||q[1]>H-2)continue;
    if(Math.abs(q[0]-lx)<54&&Math.abs(q[1]-ly)<28)continue;lx=q[0];ly=q[1];
    const txt=Math.round(v)+'°';x.lineWidth=3;x.strokeStyle=LIGHT?'rgba(255,255,255,.9)':'rgba(0,0,0,.8)';x.strokeText(txt,q[0],q[1]-8);
    x.fillStyle=LIGHT?'#1a1e16':'#eef2e6';x.fillText(txt,q[0],q[1]-8);}});
  x.textAlign='left';
 }
 x.restore();
 if(BASE){x.fillStyle='rgba(180,186,176,.55)';x.font='9px sans-serif';x.textAlign='left';x.fillText(BASE.attrib,7,H-7);}
 // Mercator: sc is px per full-world-x; ground metres per world-x shrink with cos(lat)
 const midLat=(BOUNDS.la0+BOUNDS.la1)/2;
 const kmPerPx=(40075.017*Math.cos(midLat*Math.PI/180))/sc/VS,targets=[.1,.2,.5,1,2,5,10,20,50,100,200];
 let bar=targets[0];for(const t of targets)if(t/kmPerPx<=110)bar=t;
 const bpx=bar/kmPerPx,bx=W-pad-bpx,by=H-14;
 x.strokeStyle=LIGHT?'#5a6150':'#cfd4c7';x.lineWidth=1.5;x.beginPath();x.moveTo(bx,by);x.lineTo(bx+bpx,by);
 x.moveTo(bx,by-3);x.lineTo(bx,by+3);x.moveTo(bx+bpx,by-3);x.lineTo(bx+bpx,by+3);x.stroke();
 x.fillStyle=LIGHT?'#5a6150':'#cfd4c7';x.font='10px sans-serif';x.textAlign='center';x.fillText(bar<1?(bar*1000)+' m':bar+' km',bx+bpx/2,by-6);x.textAlign='left';
 if(VS>1){x.textAlign='right';x.fillStyle='#8a9081';x.fillText(VS.toFixed(1)+'×',W-pad,20);x.textAlign='left';}
 $('maplg').innerHTML=legendHTML();
}
$('modes').innerHTML=MODES.map(([k,l])=>`<button data-m="${k}"${k===MODE?' class="on"':''}>${l}</button>`).join('');
$('modes').querySelectorAll('button').forEach(b=>b.onclick=()=>{MODE=b.dataset.m;
 $('modes').querySelectorAll('button').forEach(z=>z.classList.toggle('on',z===b));drawMap();});
$('gapchk').onchange=e=>{GAPS=e.target.checked;drawMap();};
$('joltchk').onchange=e=>{JOLTS=e.target.checked;drawMap();};
function zoomAt(cx,cy,f){const ns=Math.max(1,Math.min(60,VS*f));f=ns/VS;VTx=cx-(cx-VTx)*f;VTy=cy-(cy-VTy)*f;VS=ns;
 if(VS<=1.001){VS=1;VTx=0;VTy=0;}drawMap();}
const cvs=$('map');cvs.style.cursor='grab';
cvs.addEventListener('wheel',e=>{e.preventDefault();const r=cvs.getBoundingClientRect();
 zoomAt(e.clientX-r.left,e.clientY-r.top,e.deltaY<0?1.18:1/1.18);},{passive:false});
let drag=null;
cvs.addEventListener('pointerdown',e=>{drag={x:e.clientX,y:e.clientY};try{cvs.setPointerCapture(e.pointerId);}catch(_){}cvs.style.cursor='grabbing';});
cvs.addEventListener('pointermove',e=>{if(!drag)return;VTx+=e.clientX-drag.x;VTy+=e.clientY-drag.y;drag={x:e.clientX,y:e.clientY};drawMap();});
cvs.addEventListener('pointerup',()=>{drag=null;cvs.style.cursor='grab';});
cvs.addEventListener('pointerleave',()=>{drag=null;});
cvs.addEventListener('dblclick',()=>{VS=1;VTx=0;VTy=0;drawMap();});
const cctr=()=>[cvs.getBoundingClientRect().width/2,(+cvs.dataset.h)/2];
$('zin').onclick=()=>{const m=cctr();zoomAt(m[0],m[1],1.5);};
$('zout').onclick=()=>{const m=cctr();zoomAt(m[0],m[1],1/1.5);};
$('zreset').onclick=()=>{VS=1;VTx=0;VTy=0;drawMap();};
drawMap();
addEventListener('resize',()=>{VS=1;VTx=0;VTy=0;drawMap();});

// ---- surfaces table -------------------------------------------------------
if(D.surfaces&&D.surfaces.length){
 $('surflg').textContent=`${T.offroadKm||0} km off-road · ${T.roughKm||0} km rough — from chassis vibration`;
 $('surfrows').innerHTML=D.surfaces.map(s=>{
  const t=s.kind==='offroad'?'<span class="tag offroad">OFF-ROAD</span>':'<span class="tag rough">ROUGH</span>';
  return `<tr><td>${t}</td><td>${s.atKm} km</td><td>${s.km} km</td><td>${s.peakG} g</td>
   <td class="lg">${s.frm[0].toFixed(4)}, ${s.frm[1].toFixed(4)}</td></tr>`;}).join('');
}else{$('surfPanel').style.display='none';}

// ---- charts ---------------------------------------------------------------
function chart(id,series,color,fill){
 const c=$(id),x=fit(c),W=c.getBoundingClientRect().width,H=+c.dataset.h,pad=24;
 if(!series||!series.length){c.closest('.panel').style.display='none';return;}
 const xs=series.map(p=>p[0]),ys=series.map(p=>p[1]);
 const x0=Math.min(...xs),x1=Math.max(...xs),y0=Math.min(...ys,0),y1=(Math.max(...ys)*1.1)||1;
 const PX=v=>pad+(v-x0)/((x1-x0)||1)*(W-2*pad),PY=v=>H-pad-(v-y0)/((y1-y0)||1)*(H-2*pad);
 x.clearRect(0,0,W,H);x.strokeStyle='#20241c';x.lineWidth=1;
 [0,.5,1].forEach(f=>{const yv=y0+(y1-y0)*f,y=PY(yv);x.beginPath();x.moveTo(pad,y);x.lineTo(W-pad,y);x.stroke();
  x.fillStyle='#7c8274';x.font='10px sans-serif';x.fillText(yv.toFixed(0),4,y-2);});
 x.beginPath();series.forEach((p,i)=>{const X=PX(p[0]),Y=PY(p[1]);i?x.lineTo(X,Y):x.moveTo(X,Y);});
 x.lineTo(PX(xs[xs.length-1]),PY(y0));x.lineTo(PX(xs[0]),PY(y0));x.closePath();x.fillStyle=fill;x.fill();
 x.beginPath();series.forEach((p,i)=>{const X=PX(p[0]),Y=PY(p[1]);i?x.lineTo(X,Y):x.moveTo(X,Y);});
 x.strokeStyle=color;x.lineWidth=1.5;x.lineJoin='round';x.stroke();
 x.fillStyle='#7c8274';x.font='10px sans-serif';x.fillText('0 km',pad,H-6);x.fillText(x1.toFixed(0)+' km',W-pad-34,H-6);
}
chart('elev',D.series.elev,'#c0a35a','rgba(192,163,90,.18)');
chart('lean',D.series.lean,A,'rgba(197,245,66,.22)');
chart('speed',D.series.speed,COOL,'rgba(74,163,255,.18)');

// ---- G-force friction circle ----------------------------------------------
(function(){
 const P=G.gg;
 if(!P||!P.length){$('ggPanel').style.display='none';return;}
 const c=$('gg'),x=fit(c),W=c.getBoundingClientRect().width,H=+c.dataset.h;
 x.clearRect(0,0,W,H);
 let mAbs=0.6;P.forEach(p=>{mAbs=Math.max(mAbs,Math.abs(p[0]),Math.abs(p[1]));});
 const maxG=Math.min(2,Math.max(1,Math.ceil(mAbs*2)/2));
 const cx=W/2,cy=H/2,R=Math.min(W,H)/2-30;
 x.strokeStyle='#20241c';x.lineWidth=1;
 for(let g=0.5;g<=maxG+1e-6;g+=0.5){const rr=g/maxG*R;
  x.beginPath();x.arc(cx,cy,rr,0,7);x.stroke();
  x.fillStyle='#6f766a';x.font='10px sans-serif';x.textAlign='left';x.fillText(g.toFixed(1)+'g',cx+rr-4,cy-4);}
 x.strokeStyle='#2a2e25';x.beginPath();x.moveTo(cx-R,cy);x.lineTo(cx+R,cy);x.moveTo(cx,cy-R);x.lineTo(cx,cy+R);x.stroke();
 const[slo,shi]=D.speedRange;
 const spc=v=>{const t=clamp((v-slo)/((shi-slo)||1));return t<.5?lerp(COOL,A,t*2):lerp(A,WARM,(t-.5)*2);};
 P.forEach(p=>{const px=cx+p[0]/maxG*R,py=cy-p[1]/maxG*R;
  x.beginPath();x.arc(px,py,2,0,7);x.globalAlpha=.5;x.fillStyle=spc(p[2]);x.fill();});
 x.globalAlpha=1;
 x.fillStyle='#9aa093';x.font='600 10px sans-serif';x.textAlign='center';
 x.fillText('ACCELERATE',cx,cy-R-9);x.fillText('BRAKE',cx,cy+R+16);
 x.save();x.translate(cx-R-10,cy);x.rotate(-Math.PI/2);x.fillText('LEFT',0,0);x.restore();
 x.save();x.translate(cx+R+10,cy);x.rotate(Math.PI/2);x.fillText('RIGHT',0,0);x.restore();
 x.textAlign='left';
 // relatable reference — turn the g numbers into something you can feel
 if($('ggref')){
  const feel=cg==null?'':(cg>=0.9?'harder than most rollercoasters yank you sideways'
   :cg>=0.6?"about the sideways yank of a rollercoaster"
   :cg>=0.4?'the pull of a sports car driven hard through a bend'
   :'a relaxed, easy cornering pace');
  const you=cg!=null?`Your deepest corner pulled <b style="color:${A}">${cg.toFixed(2)} g</b> sideways — ${feel}. `:'';
  $('ggref').innerHTML=you+`<b>What a "g" feels like:</b> <b style="color:${A}">1 g</b> is your whole body weight — the pull of gravity. `
   +`A firm car brake ≈ 0.4 g · a rollercoaster ≈ 0.8 g · a fighter-jet or F1 corner ≈ 4–5 g. `
   +`Distance from the centre of the plot = how many g you were pulling at that moment.`;
 }
})();

(function(){
 const c=$('leandist'),x=fit(c),W=c.getBoundingClientRect().width,H=+c.dataset.h;
 const L=D.leanDist,n=L.labels.length,mx=Math.max(1,...L.left,...L.right);
 const gutter=58,cx=gutter+(W-gutter)/2,half=(W-gutter)/2-44,top=18,rowH=(H-top-6)/n;
 x.clearRect(0,0,W,H);x.fillStyle='#7c8274';x.font='10px sans-serif';x.textAlign='center';
 x.fillText('◀ LEFT',cx-half*0.5,11);x.fillText('RIGHT ▶',cx+half*0.5,11);
 x.strokeStyle='#2a2e25';x.lineWidth=1;x.beginPath();x.moveTo(cx,top-2);x.lineTo(cx,H-6);x.stroke();
 for(let i=0;i<n;i++){const cy=top+i*rowH+rowH/2,h=Math.min(16,rowH*0.56);
  const lw=L.left[i]/mx*half,rw=L.right[i]/mx*half;
  x.fillStyle='#cfd4c7';x.font='600 11px sans-serif';x.textAlign='right';x.fillText(L.labels[i],gutter-8,cy+4);
  x.fillStyle=COOL;x.fillRect(cx-lw,cy-h/2,lw,h);x.fillStyle=A;x.fillRect(cx,cy-h/2,rw,h);
  x.fillStyle='#7c8274';x.font='10px sans-serif';
  if(L.left[i]>0){x.textAlign='right';x.fillText(hm(L.left[i]),cx-lw-6,cy+3);}
  if(L.right[i]>0){x.textAlign='left';x.fillText(hm(L.right[i]),cx+rw+6,cy+3);}
 }
})();

$('srows').innerHTML=D.sessions.map(r=>{
 const brk=r.breaks+(r.breakMin?` · ${hm(r.breakMin*60)}`:'');
 const tag=r.timeReliable?'':' <span class="tag warn">by location</span>';
 const rt=r.bridgedKm?` <span class="lg" style="color:${GAPC}">(+${r.bridgedKm} routed)</span>`:'';
 return `<tr><td><b>${r.name}</b>${tag}</td><td>${r.files}</td><td>${brk}</td>
  <td>${r.km}${rt}</td><td>${hm(r.movingS)}</td><td>${r.topKmh.toFixed(0)}</td>
  <td>${r.maxLean.toFixed(0)}°</td><td>${r.corners} <span class="lg">(${r.cornersL}/${r.cornersR})</span></td></tr>`;}).join('');

$('seglg').textContent=D.idleBoots?`${D.segments.length} ridden · ${D.idleBoots} idle boots hidden`:'';
$('rows').innerHTML=D.segments.map(r=>
 `<tr><td>${r.name}</td><td>${r.km}</td><td>${hm(r.movingS)}</td><td>${r.stops}</td>
  <td>${r.topKmh.toFixed(0)}</td><td>${r.maxLean.toFixed(0)}°</td>
  <td>${r.cornersL}/${r.cornersR}</td><td>${r.gaps}</td></tr>`).join('');

const warns=D.warnings||[];
if(warns.length){$('warn').innerHTML=warns.map(w=>'• '+w).join('<br>');}else{$('warnPanel').style.display='none';}
</script>
"""
