"""Basemap tile math + payload embedding — all offline (no network)."""
from __future__ import annotations

import os

from motonav import basemap
from motonav.report import render_html
from motonav.segment import discover_rides
from motonav.stats import summarize

from .synth import RideSpec, write_csv


def test_deg2tile_origin_and_center():
    # (0,0) sits at the centre of the world → the middle tile boundary at zoom z.
    x, y = basemap._deg2tile(0.0, 0.0, 4)
    assert abs(x - 8.0) < 1e-6 and abs(y - 8.0) < 1e-6
    # a known slippy reference: Goa area at z12 lands on tile x=2889.
    x, _ = basemap._deg2tile(15.45, 74.0, 12)
    assert int(x) == 2889


def test_pick_zoom_shrinks_to_fit_tile_budget():
    # a large bbox (~1°) must drop to a lower zoom to stay within the tile cap,
    # while a tiny bbox can stay high-zoom.
    big = (14.0, 74.0, 15.0, 75.0)
    small = (15.40, 74.00, 15.42, 74.02)
    zb, *_ = basemap._pick_zoom(big, max_tiles=48)
    zs, *_ = basemap._pick_zoom(small, max_tiles=48)
    assert zb < zs
    # the chosen grid actually fits the budget
    z, x0, y0, x1, y1 = basemap._pick_zoom(big, max_tiles=48)
    assert (x1 - x0 + 1) * (y1 - y0 + 1) <= 48


def test_build_none_on_degenerate_bbox():
    assert basemap.build(None) is None
    assert basemap.build((15.0, 74.0, 15.0, 74.0)) is None  # zero-area


def _views(tmp_path):
    from motonav.bridge import plan_route
    from motonav.geo import fixed_track
    from motonav.session import group_sessions
    write_csv(os.path.join(tmp_path, "ride_1.csv"),
              RideSpec(duration_s=60, corners=[(10, 3, 20)]))
    rides = discover_rides(str(tmp_path))
    by_name = {r.name: summarize(r.name, r.samples) for r in rides}
    views = []
    for sess in group_sessions(rides):
        route = plan_route([fixed_track(r.samples) for r in sess.rides])
        views.append((sess, route, [by_name[r.name] for r in sess.rides]))
    return views


def test_render_embeds_basemap_payload(tmp_path):
    # A synthetic basemap dict must ride through into the HTML unchanged (the
    # data URI baked in), and the abstract-map path must stay the default.
    fake = {"z": 12, "attrib": "© OpenStreetMap © CARTO",
            "tiles": [{"x": 2889, "y": 1870, "uri": "data:image/png;base64,AAAA"}]}
    html = render_html(_views(tmp_path), basemap=fake)
    assert "data:image/png;base64,AAAA" in html
    assert "CARTO" in html   # attribution present (json escapes © to ©)
    # default: no basemap → the key is null, no tile data URIs
    plain = render_html(_views(tmp_path))
    assert '"basemap": null' in plain or '"basemap":null' in plain
