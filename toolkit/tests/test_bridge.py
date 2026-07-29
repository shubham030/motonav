"""Route-completion: gap splitting + road bridging (network mocked)."""
from __future__ import annotations

from motonav.bridge import close_loop, plan_route, straight_line
from motonav.geo import haversine_km
from motonav.schema import Sample


def mk(coords: list[tuple[float, float]]) -> list[Sample]:
    return [Sample(t_ms=i * 100, lat=la, lon=lo, speed_kmh=30.0, fix=1)
            for i, (la, lo) in enumerate(coords)]


def fake_router(a, b):
    d = haversine_km(a[0], a[1], b[0], b[1]) * 1.3  # roads are longer than crow-fly
    mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    return d, [a, mid, b], False, d / 35 * 60


# Two tight clusters ~2.2 km apart: within a cluster steps are ~0.05 km.
_TWO_CLUSTERS = [(15.400, 73.80), (15.4005, 73.80), (15.420, 73.80), (15.4205, 73.80)]


def test_splits_at_gap_without_router():
    r = plan_route([mk(_TWO_CLUSTERS)], router=None)
    assert len(r.segments) == 2          # the 2.2 km hole splits the line
    assert r.bridges == []               # no router -> no connector drawn
    assert r.bridged_km == 0.0
    assert r.logged_km > 0               # intra-cluster distance counted


def test_bridges_gap_with_router():
    r = plan_route([mk(_TWO_CLUSTERS)], router=fake_router)
    assert len(r.segments) == 2
    assert len(r.bridges) == 1
    assert r.bridges[0].kind == "road"
    assert r.bridged_km > 2.0            # ~2.2 km * 1.3


def test_far_gap_is_a_journey_break_not_a_bridge():
    # 2nd cluster ~55 km away: beyond bridge_max_km -> no fake connector.
    far = [(15.40, 73.80), (15.4005, 73.80), (15.90, 73.80), (15.9005, 73.80)]
    r = plan_route([mk(far)], router=fake_router, bridge_max_km=15.0)
    assert len(r.segments) == 2
    assert r.bridges == []


def test_straight_line_fallback_when_router_fails():
    r = plan_route([mk(_TWO_CLUSTERS)], router=lambda a, b: None)
    assert len(r.bridges) == 1
    assert r.bridges[0].kind == "straight"


def test_ferry_kind_detected():
    def ferry_router(a, b):
        return haversine_km(a[0], a[1], b[0], b[1]), [a, b], True, 10.0
    r = plan_route([mk(_TWO_CLUSTERS)], router=ferry_router)
    assert r.bridges[0].kind == "ferry"


def test_bridges_across_consecutive_rides():
    # end of ride 1 ~2 km from start of ride 2 -> one bridge joins them.
    ride1 = mk([(15.400, 73.80), (15.4005, 73.80)])
    ride2 = mk([(15.420, 73.80), (15.4205, 73.80)])
    r = plan_route([ride1, ride2], router=fake_router)
    assert len(r.bridges) == 1


def test_straight_line_helper():
    km, pts, ferry, mins = straight_line((15.0, 73.0), (15.1, 73.0))
    assert 10 < km < 12 and pts[0] == (15.0, 73.0) and not ferry and mins > 0


def test_close_loop_adds_return_leg():
    # An open arc: last fix (15.404) is ~0.4 km from the first (15.400).
    r = plan_route([mk([(15.400, 73.80), (15.401, 73.80),
                        (15.403, 73.80), (15.404, 73.80)])])
    before = len(r.bridges)
    close_loop(r, fake_router)
    assert len(r.bridges) == before + 1
    assert r.bridges[-1].frm == (15.404, 73.80)   # from last fix
    assert r.bridges[-1].to == (15.400, 73.80)    # back to first
    assert r.bridged_km > 0


def test_close_loop_noop_when_already_closed():
    ride = [Sample(t_ms=i * 100, lat=la, lon=lo, speed_kmh=30.0, fix=1)
            for i, (la, lo) in enumerate([(15.40, 73.80), (15.401, 73.80),
                                          (15.40, 73.80)])]  # ends where it began
    r = plan_route([ride])
    n = len(r.bridges)
    close_loop(r, fake_router)
    assert len(r.bridges) == n  # nothing added


def test_close_loop_straight_fallback_without_router():
    r = plan_route([mk([(15.400, 73.80), (15.401, 73.80),
                        (15.403, 73.80), (15.404, 73.80)])])
    close_loop(r, router=None)
    assert r.bridges[-1].kind == "straight"
