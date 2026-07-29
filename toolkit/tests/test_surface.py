"""Rough / off-road detection from chassis vibration."""
from __future__ import annotations

from motonav.detect import roughness_series, surface_sections
from motonav.schema import Sample


def _track(rough_lo, rough_hi, n=220, amp=0.6):
    """A straight moving track; between [rough_lo, rough_hi) the vertical accel
    alternates hard (a shaking chassis), elsewhere it's near-steady 1 g."""
    out = []
    for i in range(n):
        shake = amp if rough_lo <= i < rough_hi else 0.02
        az = 1.0 + (shake if i % 2 else -shake)
        out.append(Sample(t_ms=i * 100, lat=15.0 + i * 1e-4, lon=73.0,
                          speed_kmh=30.0, fix=1, imu=(0.0, 0.0, az, 0.0, 0.0, 0.0)))
    return out


def test_roughness_high_in_shaken_section():
    r = roughness_series(_track(80, 150))
    assert max(r[90:140]) > 0.3          # shaken stretch is rough
    assert max(r[0:60]) < 0.1            # smooth stretch is calm


def test_detects_a_rough_or_offroad_section():
    secs = surface_sections(_track(80, 150), min_km=0.1)
    assert secs
    s = max(secs, key=lambda x: x.km)
    assert s.kind in ("rough", "offroad")
    assert s.peak_g > 0.3
    assert 15.006 < s.frm[0] < 15.017   # located within the injected range


def test_smooth_track_has_no_sections():
    assert surface_sections(_track(0, 0)) == []


def test_no_imu_no_sections():
    plain = [Sample(t_ms=i * 100, lat=15.0 + i * 1e-4, lon=73.0, speed_kmh=30.0, fix=1)
             for i in range(100)]
    assert surface_sections(plain) == []
    assert max(roughness_series(plain)) == 0.0
