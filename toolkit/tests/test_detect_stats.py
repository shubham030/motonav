"""Detection + summary accuracy against synthetic ground truth."""
from __future__ import annotations

import os

from motonav import summarize
from motonav.detect import corners, mount_bias, motion
from motonav.geo import fixed_track, track_distance_km
from motonav.load import read_samples

from .synth import RideSpec, write_csv


def _samples(tmp_path, spec, name="ride_1.csv"):
    return read_samples(write_csv(os.path.join(tmp_path, name), spec))


def test_mount_bias_from_straight_line_riding(tmp_path):
    # 3° tilted mount; straight-line moving samples recover it.
    s = _samples(tmp_path, RideSpec(duration_s=60, mount_bias_deg=3.0))
    assert abs(mount_bias(s) - 3.0) < 0.6


def test_mount_bias_ignores_sidestand_lean():
    # A parked bike leans hard left on its sidestand. That stopped lean must NOT
    # be mistaken for mount tilt — the reference is upright straight-line riding.
    from motonav.schema import Sample
    ride = [Sample(t_ms=i * 100, lat=15.4 + i * 1e-4, lon=73.8, speed_kmh=40.0,
                   heading=90.0, lean=2.0) for i in range(400)]        # bias +2°
    parked = [Sample(t_ms=(400 + i) * 100, lat=15.44, lon=73.8, speed_kmh=0.0,
                     heading=90.0, lean=-9.0) for i in range(300)]     # sidestand
    assert abs(mount_bias(ride + parked) - 2.0) < 1.0


def test_corner_detection_counts_and_direction(tmp_path):
    spec = RideSpec(duration_s=60, mount_bias_deg=0.0,
                    corners=[(10, 3, 25), (30, 3, -20)])  # one right, one left
    s = _samples(tmp_path, spec)
    cs = corners(s)
    assert len(cs) == 2
    dirs = {c.direction for c in cs}
    assert dirs == {"L", "R"}
    assert max(c.peak_deg for c in cs) >= 20


def test_single_sample_spike_is_not_a_corner(tmp_path):
    # A 0.1 s lean spike must not register (below CORNER_MIN_S).
    spec = RideSpec(duration_s=30, mount_bias_deg=0.0, corners=[(10, 0.1, 40)])
    assert corners(_samples(tmp_path, spec)) == []


def test_glitch_fix_excluded_from_distance(tmp_path):
    clean = _samples(tmp_path, RideSpec(duration_s=60, speed_kmh=40), "a.csv")
    glitched = _samples(tmp_path, RideSpec(duration_s=60, speed_kmh=40,
                                           glitch_at_s=30), "b.csv")
    d_clean = track_distance_km(fixed_track(clean))
    d_glitch = track_distance_km(fixed_track(glitched))
    # ~40 km/h for 60 s ≈ 0.67 km; a 7 km teleport would blow that up if kept.
    assert abs(d_clean - d_glitch) < 0.05
    assert d_glitch < 1.0


def test_hysteresis_stop_count(tmp_path):
    spec = RideSpec(duration_s=120, stops=[(30, 30), (80, 20)])
    s = _samples(tmp_path, spec)
    m = motion(s)
    assert m.stops == 2
    assert m.stopped_s > 40  # both stops counted in stopped time


def test_summary_smoke_and_totals(tmp_path):
    spec = RideSpec(duration_s=120, speed_kmh=50, corners=[(20, 4, 22)],
                    stops=[(60, 20)], include_epoch=True)
    st = summarize("ride_1", _samples(tmp_path, spec))
    assert st.distance_km > 0.5
    assert st.top_speed_kmh >= 45
    assert st.corner_count >= 1
    assert st.stops == 1
    assert st.has_wall_clock is True
    assert st.warnings == []


def test_imu_only_log_warns_not_crashes(tmp_path):
    p = os.path.join(tmp_path, "ride_x.csv")
    with open(p, "w") as f:
        f.write("t_ms,lat,lon,speed_kmh,lean,fix\n")
        for i in range(50):
            f.write(f"{i*100},0,0,0,{i%5},0\n")  # no fix, at (0,0)
    st = summarize("ride_x", read_samples(p))
    assert st.distance_km == 0.0
    assert any("no usable GPS" in w for w in st.warnings)
