"""Session grouping — combine ride files that are one real outing."""
from __future__ import annotations

from motonav.schema import Sample
from motonav.segment import Ride
from motonav.session import group_sessions

E = 1_760_000_000_000   # a plausible 2025 base epoch (ms)
MIN = 60_000
HOUR = 3_600_000


def mkride(name, start_epoch=None, dur_min=15, lat0=15.40, n=40):
    step = int(dur_min * MIN / n)
    samples = []
    for i in range(n):
        t = i * step
        ep = None if start_epoch is None else start_epoch + t
        samples.append(Sample(t_ms=t, lat=lat0 + i * 1e-4, lon=73.80,
                              speed_kmh=30.0, fix=1, epoch_ms=ep))
    return Ride(name=name, index=0, source=name, samples=samples)


def _end_epoch(r):
    return r.samples[-1].epoch_ms


def test_merges_rides_within_the_gap():
    r1 = mkride("RIDE_1", E, dur_min=20)
    r2 = mkride("RIDE_2", _end_epoch(r1) + 30 * MIN)   # 30-min break
    s = group_sessions([r1, r2], gap_hours=2.0)
    assert len(s) == 1 and len(s[0].rides) == 2 and s[0].time_reliable
    assert round(s[0].breaks_min[0]) == 30


def test_splits_on_a_long_break():
    r1 = mkride("RIDE_1", E, dur_min=20)
    r2 = mkride("RIDE_2", _end_epoch(r1) + 3 * HOUR)    # overnight-ish
    s = group_sessions([r1, r2], gap_hours=2.0)
    assert len(s) == 2


def test_three_rides_one_session():
    r1 = mkride("RIDE_1", E, dur_min=15)
    r2 = mkride("RIDE_2", _end_epoch(r1) + 20 * MIN)
    r3 = mkride("RIDE_3", None)  # a no-clock boot mid-outing
    r3 = mkride("RIDE_3", _end_epoch(r2) + 25 * MIN)
    s = group_sessions([r1, r2, r3], gap_hours=2.0)
    assert len(s) == 1 and len(s[0].rides) == 3


def test_spatial_fallback_merges_contiguous_when_no_clock():
    r1 = mkride("RIDE_1", None, lat0=15.40)             # ends ~15.4039
    r2 = mkride("RIDE_2", None, lat0=15.4039)           # starts where r1 ended
    s = group_sessions([r1, r2])
    assert len(s) == 1 and s[0].time_reliable is False  # flagged: can't trust time


def test_spatial_fallback_splits_when_far_and_no_clock():
    r1 = mkride("RIDE_1", None, lat0=15.40)
    r2 = mkride("RIDE_2", None, lat0=15.90)             # ~55 km away
    s = group_sessions([r1, r2])
    assert len(s) == 2


def test_clock_reset_backwards_falls_back_to_space():
    # RTC backup died: r2's epoch is re-seeded to an OLDER time than r1's end.
    r1 = mkride("RIDE_1", E + 10 * HOUR, lat0=15.40)
    r2 = mkride("RIDE_2", E, lat0=15.4039)              # earlier epoch, but same spot
    s = group_sessions([r1, r2], gap_hours=2.0)
    assert len(s) == 1 and s[0].time_reliable is False
