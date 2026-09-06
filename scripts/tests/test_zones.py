#!/usr/bin/env python3
"""Zone geometry and model tests (polygon/circle, altitude bands, crossings)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from realgazebo_gui.support.zones import (
    normalize_zone,
    segment_intersects_zone,
    zone_blocks_task,
    zone_boundary_distance_xy,
    zone_contains,
    zone_label,
)

SQUARE = {"zone_id": 1, "kind": "keep_out", "shape": "polygon",
          "points": [[0, 0], [10, 0], [10, 10], [0, 10]], "enabled": True,
          "min_alt": None, "max_alt": None, "name": "", "center": None, "radius": 0.0}
CIRCLE = {"zone_id": 2, "kind": "keep_out", "shape": "circle", "center": [20.0, 0.0],
          "radius": 5.0, "points": [], "enabled": True, "min_alt": None, "max_alt": None, "name": ""}


def test_polygon_contains():
    assert zone_contains(SQUARE, 5, 5)
    assert not zone_contains(SQUARE, 15, 5)


def test_circle_contains():
    assert zone_contains(CIRCLE, 22, 0)
    assert not zone_contains(CIRCLE, 26, 0)


def test_altitude_band():
    banded = dict(SQUARE, min_alt=10.0, max_alt=30.0)
    assert zone_contains(banded, 5, 5, 20.0)
    assert not zone_contains(banded, 5, 5, 5.0)
    assert not zone_contains(banded, 5, 5, 40.0)
    assert zone_contains(banded, 5, 5, None)  # unknown altitude: horizontal only


def test_boundary_distance():
    assert zone_boundary_distance_xy(SQUARE, 5, 5) == 0.0
    assert abs(zone_boundary_distance_xy(SQUARE, 13, 5) - 3.0) < 1e-9
    assert abs(zone_boundary_distance_xy(CIRCLE, 28, 0) - 3.0) < 1e-9


def test_segment_intersection():
    # Crosses the square without either endpoint inside.
    assert segment_intersects_zone(SQUARE, -5, 5, 15, 5)
    assert not segment_intersects_zone(SQUARE, -5, 15, 15, 15)
    # Chord through the circle.
    assert segment_intersects_zone(CIRCLE, 20, -10, 20, 10)
    assert not segment_intersects_zone(CIRCLE, 30, -10, 30, 10)


def test_zone_blocks_task():
    zones = [SQUARE, {"zone_id": 3, "kind": "keep_in", "shape": "polygon",
                      "points": [[-50, -50], [50, -50], [50, 50], [-50, 50]],
                      "enabled": True, "min_alt": None, "max_alt": None, "name": "",
                      "center": None, "radius": 0.0}]
    assert zone_blocks_task(zones, 5, 5, 8.0)        # inside keep-out
    assert not zone_blocks_task(zones, 30, 30, 8.0)  # inside keep-in, outside keep-out
    assert zone_blocks_task(zones, 60, 60, 8.0)      # outside the keep-in


def test_disabled_zone_ignored():
    disabled = dict(SQUARE, enabled=False)
    assert not zone_blocks_task([disabled], 5, 5, 8.0)


def test_normalize_backward_compat_and_rejects():
    old = {"zone_id": 7, "kind": "keep_out", "points": [[0, 0], [4, 0], [4, 4]]}
    z = normalize_zone(old)
    assert z["shape"] == "polygon" and z["enabled"] is True and z["min_alt"] is None
    assert normalize_zone({"kind": "keep_out", "points": [[0, 0], [1, 1]]}) is None
    assert normalize_zone({"shape": "circle", "center": [0, 0], "radius": 0.0}) is None
    circle = normalize_zone({"shape": "circle", "center": [1, 2], "radius": 3.5, "kind": "keep_in"})
    assert circle["radius"] == 3.5 and circle["kind"] == "keep_in"


def test_zone_label():
    named = dict(SQUARE, name="활주로", min_alt=0.0, max_alt=30.0)
    label = zone_label(named)
    assert "활주로" in label and "0~30m" in label
    off = dict(SQUARE, enabled=False)
    assert "(꺼짐)" in zone_label(off)


if __name__ == "__main__":
    failures = 0
    for name, func in sorted(globals().items()):
        if name.startswith("test_") and callable(func):
            try:
                func()
                print(f"PASS {name}")
            except AssertionError as exc:
                failures += 1
                print(f"FAIL {name}: {exc}")
    raise SystemExit(1 if failures else 0)
