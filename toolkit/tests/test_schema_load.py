"""Schema mapping + tolerant loading — the accuracy fix over positional parsing."""
from __future__ import annotations

import os

from motonav.load import read_samples
from motonav.schema import build_column_map

from .synth import DEFAULT_COLS, RideSpec, write_csv


def test_column_map_by_name_not_position():
    # A reordered header with an inserted epoch_ms column must still map right.
    header = ["epoch_ms", "t_ms", "lon", "lat", "fix", "speed_kmh", "lean"]
    cm = build_column_map(header)
    assert cm["lat"] == 3 and cm["lon"] == 2 and cm["epoch_ms"] == 0


def test_alias_and_unit_suffix_resolution():
    header = ["millis", "Latitude", "Longitude", "Speed (km/h)", "roll"]
    cm = build_column_map(header)
    assert cm["t_ms"] == 0 and cm["lat"] == 1 and cm["speed_kmh"] == 3 and cm["lean"] == 4


def test_missing_required_raises():
    import pytest
    with pytest.raises(ValueError):
        build_column_map(["speed_kmh", "lean"])  # no t_ms/lat/lon


def test_inserted_column_does_not_shift_fields(tmp_path):
    # The regression that motivated the rewrite: firmware adds epoch_ms; a
    # positional parser would read every following field from the wrong column.
    p = os.path.join(tmp_path, "ride_1.csv")
    write_csv(p, RideSpec(duration_s=5, include_epoch=True,
                          columns=("epoch_ms", *DEFAULT_COLS)))
    samples = read_samples(p)
    assert samples
    assert all(s.fix == 1 for s in samples)
    assert all(abs(s.lat - 15.4) < 0.5 for s in samples)  # lat not misread as sats
    assert samples[0].has_epoch


def test_tolerates_partial_and_blank_rows(tmp_path):
    p = os.path.join(tmp_path, "ride_2.csv")
    with open(p, "w") as f:
        f.write("t_ms,lat,lon,speed_kmh,lean,fix\n")
        f.write("100,15.4,73.8,40,5,1\n")
        f.write("\n")                 # blank
        f.write("200,15.4,73.8\n")    # truncated -> optional fields None, still kept
        f.write("garbage,x,y\n")      # unparseable required -> dropped
        f.write("300,15.4,73.8,42,6,1\n")
    samples = read_samples(p)
    assert [s.t_ms for s in samples] == [100, 200, 300]
    assert samples[1].speed_kmh == 0.0  # truncated row's missing field defaulted


def test_missing_optional_column_is_none(tmp_path):
    p = os.path.join(tmp_path, "ride_3.csv")
    with open(p, "w") as f:
        f.write("t_ms,lat,lon,speed_kmh,fix\n")  # no lean column at all
        f.write("100,15.4,73.8,40,1\n")
    samples = read_samples(p)
    assert samples[0].lean is None
