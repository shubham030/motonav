"""Ride discovery (no hardcoded ride numbers) + report rendering."""
from __future__ import annotations

import os

from motonav.report import render_html, render_markdown
from motonav.segment import discover_rides, split_on_boot_resets
from motonav.stats import summarize

from .synth import RideSpec, write_csv


def test_discovers_and_orders_by_boot_counter(tmp_path):
    # Written out of order; must come back ordered by the filename counter.
    for n in (7, 2, 40):
        write_csv(os.path.join(tmp_path, f"RIDE_{n}.CSV"),
                  RideSpec(duration_s=30, speed_kmh=35))
    rides = discover_rides(str(tmp_path))
    assert [r.index for r in rides] == [2, 7, 40]


def test_recurses_into_subfolders(tmp_path):
    sub = os.path.join(tmp_path, "raw")
    os.makedirs(sub)
    write_csv(os.path.join(sub, "ride_1.csv"), RideSpec(duration_s=30))
    assert len(discover_rides(str(tmp_path))) == 1


def test_split_on_boot_reset():
    from motonav.schema import Sample
    a = [Sample(t_ms=t, lat=1, lon=1) for t in (100_000, 200_000, 300_000)]
    b = [Sample(t_ms=t, lat=1, lon=1) for t in (10, 110)]  # millis restarted near 0
    sessions = split_on_boot_resets(a + b)
    assert len(sessions) == 2
    assert [len(s) for s in sessions] == [3, 2]


def test_short_rides_dropped(tmp_path):
    write_csv(os.path.join(tmp_path, "ride_1.csv"), RideSpec(duration_s=30))
    # 3 samples < default min_samples of 10
    p = os.path.join(tmp_path, "ride_2.csv")
    with open(p, "w") as f:
        f.write("t_ms,lat,lon,fix\n0,15.4,73.8,1\n100,15.4,73.8,1\n200,15.4,73.8,1\n")
    assert len(discover_rides(str(tmp_path))) == 1


def _views(tmp_path):
    from motonav.bridge import plan_route
    from motonav.geo import fixed_track
    from motonav.session import group_sessions
    rides = discover_rides(str(_two_rides(tmp_path)))
    by_name = {r.name: summarize(r.name, r.samples) for r in rides}
    views = []
    for sess in group_sessions(rides):
        route = plan_route([fixed_track(r.samples) for r in sess.rides])
        views.append((sess, route, [by_name[r.name] for r in sess.rides]))
    return views


def test_markdown_and_html_render(tmp_path):
    views = _views(tmp_path)
    md = render_markdown(views)
    assert "ride report" in md.lower() and "| km |" in md and "Session" in md
    html = render_html(views)
    assert html.strip().startswith("<!doctype html>")
    assert "__DATA__" not in html  # payload substituted
    assert "motonav" in html.lower()


def test_html_js_does_not_shadow_reserved_globals(tmp_path):
    # `const top = ...` silently aborts the whole <script> (top === window.top),
    # blanking the dashboard — and a string test can't see it run. Guard the
    # class of bug: no const/let may reuse a read-only window global.
    import re
    html = render_html(_views(tmp_path))
    reserved = {"top", "name", "open", "parent", "self",
                "closed", "status", "length", "origin", "event"}
    declared = set(re.findall(r"\b(?:const|let)\s+([A-Za-z_$][\w$]*)", html))
    assert not (reserved & declared), f"JS shadows window globals: {reserved & declared}"


def _two_rides(tmp_path):
    write_csv(os.path.join(tmp_path, "ride_1.csv"),
              RideSpec(duration_s=60, corners=[(10, 3, 20)]))
    write_csv(os.path.join(tmp_path, "ride_2.csv"),
              RideSpec(duration_s=60, speed_kmh=55))
    return tmp_path
