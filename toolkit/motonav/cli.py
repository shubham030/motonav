"""Command-line entry: turn a folder (or file) of telemetry logs into reports.

    python -m motonav /path/to/sd-card
    python -m motonav rides/ --out out/ --bridge

Auto-detects every ride file, groups files that are one outing into a session
(bike switched off for a break = a new file), and writes a Markdown report plus
a rich self-contained HTML dashboard. With --bridge, the untracked GPS gaps
within a session are road-routed so the map is continuous.
"""
from __future__ import annotations

import argparse
import os
import sys

from . import basemap as basemap_mod
from . import geo
from .bridge import OsrmRouter, close_loop, plan_route
from .report import render_html, render_markdown
from .segment import discover_rides
from .session import Session, group_sessions
from .stats import summarize


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="motonav", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("input", help="a log file, or a folder of them (searched recursively)")
    p.add_argument("--out", default=".", help="output directory (default: cwd)")
    p.add_argument("--title", default="MotoNav ride report", help="report title")
    p.add_argument("--accent", default="#c5f542", help="dashboard accent colour (hex)")
    p.add_argument("--min-samples", type=int, default=10,
                   help="drop rides shorter than this many rows (default: 10)")
    p.add_argument("--session-gap", type=float, default=2.0,
                   help="rides within this many hours are one session (default: 2.0)")
    p.add_argument("--round-trip", action="store_true",
                   help="treat ALL files as one loop back to the start — combine them, "
                        "bridge every gap, and close the departure/return the GPS missed")
    p.add_argument("--one-way", action="store_true",
                   help="treat rides as one-way; skip the round-trip prompt")
    p.add_argument("--bridge", action="store_true",
                   help="road-route the untracked GPS gaps within a session (needs network)")
    p.add_argument("--osrm-url", default="https://router.project-osrm.org",
                   help="routing server for --bridge")
    p.add_argument("--bridge-max-km", type=float, default=15.0,
                   help="don't bridge gaps larger than this (separate legs)")
    p.add_argument("--fill", action="store_true",
                   help="recover distance ridden with NO GPS fix (dense forest, tunnels, "
                        "cold start): combine ALL files in RIDE-number order and OSRM-route "
                        "across every gap, including whole no-fix stretches. Implies --bridge; "
                        "no loop closing. Use when the clock is dead and the total looks low.")
    p.add_argument("--basemap", action="store_true",
                   help="bake a real CARTO-dark map under the route (needs network; "
                        "tiles are cached + embedded, so the report stays self-contained)")
    p.add_argument("--basemap-tiles", type=int, default=64,
                   help="max map tiles to fetch — caps zoom/detail vs file size (default: 64)")
    p.add_argument("--no-html", action="store_true", help="skip the HTML dashboard")
    return p


def _decide_round_trip(args) -> bool:
    """--round-trip / --one-way win; otherwise ask, if we have a terminal."""
    if args.round_trip:
        return True
    if args.one_way or not sys.stdin.isatty():
        return False
    try:
        ans = input("Round trip — combine all files into one loop back to the start? [y/N] ")
    except EOFError:
        return False
    return ans.strip().lower() in ("y", "yes")


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    if not os.path.exists(args.input):
        print(f"error: no such path: {args.input}", file=sys.stderr)
        return 2

    rides = discover_rides(args.input, min_samples=args.min_samples)
    if not rides:
        print("no rides found (no readable telemetry CSVs)", file=sys.stderr)
        return 1

    os.makedirs(args.out, exist_ok=True)
    stats_by_name = {r.name: summarize(r.name, r.samples) for r in rides}

    # A round trip is ONE loop across ALL the files (the rider confirmed it
    # returns to the start), so combine everything into a single session and
    # close it once. Otherwise, group files into sessions by time.
    round_trip = _decide_round_trip(args)
    # --round-trip and --fill both combine ALL files (in RIDE-number order) into
    # one continuous ride and bridge every gap; round-trip additionally closes
    # the loop back to the start. --fill is the point-to-point version: it fills
    # the GPS-lost stretches without pretending the ride returned home.
    combine_all = round_trip or args.fill
    if combine_all:
        rides = sorted(rides, key=lambda r: r.index)
        sessions = [Session(name="Round trip" if round_trip else "Full ride", rides=rides,
                            breaks_min=[None] * max(0, len(rides) - 1),
                            time_reliable=True)]
    else:
        sessions = group_sessions(rides, gap_hours=args.session_gap)

    router = None
    if args.bridge or args.fill:   # --fill needs routing to cross the no-fix gaps
        router = OsrmRouter(server=args.osrm_url,
                            cache_path=os.path.join(args.out, ".osrm_cache.json"))

    views = []
    for sess in sessions:
        tracks = [geo.fixed_track(r.samples) for r in sess.rides]
        # When combining the whole ride, every gap is bridged (it's all one
        # outing); otherwise respect the max-gap guard.
        max_km = 10_000.0 if combine_all else args.bridge_max_km
        route = plan_route(tracks, router=router, bridge_max_km=max_km)
        if round_trip:
            close_loop(route, router=router)
        views.append((sess, route, [stats_by_name[r.name] for r in sess.rides]))
    if router is not None:
        router.save()

    print(f"discovered {len(rides)} ride files → {len(sessions)} session(s):")
    for sess, route, rs in views:
        km = round(route.logged_km + route.bridged_km, 1)
        rel = "" if sess.time_reliable else "  (grouped by location — no reliable clock)"
        print(f"  {sess.name:<11} {len(sess.rides):>2} files  {km:>7.1f} km  "
              f"lean {max((s.max_lean_deg for s in rs), default=0):>3.0f}°  "
              f"top {max((s.top_speed_kmh for s in rs), default=0):>3.0f} km/h" + rel)

    md_path = os.path.join(args.out, "REPORT.md")
    with open(md_path, "w") as f:
        f.write(render_markdown(views, title=args.title))
    print(f"\nwrote {md_path}")

    basemap = None
    if args.basemap:
        boxes = [s.bbox for s in stats_by_name.values() if s.bbox]
        bbox = (min(b[0] for b in boxes), min(b[1] for b in boxes),
                max(b[2] for b in boxes), max(b[3] for b in boxes)) if boxes else None
        basemap = basemap_mod.build(
            bbox, cache_dir=os.path.join(args.out, ".motonav_tiles"),
            max_tiles=args.basemap_tiles)
        if basemap is None:
            print("basemap: no tiles fetched (no network or no GPS bbox) — using the "
                  "abstract map", file=sys.stderr)
        else:
            print(f"basemap: {len(basemap['tiles'])} tiles at zoom {basemap['z']}")

    if not args.no_html:
        html_path = os.path.join(args.out, "report.html")
        with open(html_path, "w") as f:
            f.write(render_html(views, title=args.title, accent=args.accent, basemap=basemap))
        print(f"wrote {html_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
