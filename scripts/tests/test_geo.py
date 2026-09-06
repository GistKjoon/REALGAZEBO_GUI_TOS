#!/usr/bin/env python3
"""Geodesy helper tests (pure math, no Qt/network)."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from realgazebo_gui.support.geo import (
    auto_zoom,
    latlon_to_meters,
    latlon_to_tile,
    meters_per_pixel,
    meters_to_latlon,
    stitched_bounds_meters,
    tile_range,
    tile_to_latlon,
)

SEOUL = (37.5665, 126.9780)


def test_meters_latlon_roundtrip():
    lat, lon = meters_to_latlon(*SEOUL, 350.0, -220.0)
    x, y = latlon_to_meters(*SEOUL, lat, lon)
    assert abs(x - 350.0) < 1e-6 and abs(y + 220.0) < 1e-6


def test_meters_scale_sanity():
    # 1 degree of latitude is ~111.3 km.
    _x, y = latlon_to_meters(*SEOUL, SEOUL[0] + 1.0, SEOUL[1])
    assert abs(y - 111319.49) < 20.0


def test_tile_math_known_values():
    # (0, 0) at zoom 1 is the center of the world: tile (1.0, 1.0).
    x, y = latlon_to_tile(0.0, 0.0, 1)
    assert abs(x - 1.0) < 1e-9 and abs(y - 1.0) < 1e-9
    lat, lon = tile_to_latlon(1, 1, 1)
    assert abs(lat) < 1e-6 and abs(lon) < 1e-6
    # Round trip through fractional tiles.
    tx, ty = latlon_to_tile(*SEOUL, 15)
    lat2, lon2 = tile_to_latlon(tx, ty, 15)
    assert abs(lat2 - SEOUL[0]) < 1e-6 and abs(lon2 - SEOUL[1]) < 1e-6


def test_meters_per_pixel():
    assert abs(meters_per_pixel(0.0, 0) - 156543.03392) < 1e-3
    assert meters_per_pixel(SEOUL[0], 16) < meters_per_pixel(SEOUL[0], 15)


def test_auto_zoom():
    near = auto_zoom(300.0, SEOUL[0])
    far = auto_zoom(8000.0, SEOUL[0])
    assert near > far, (near, far)
    assert 3 <= far <= near <= 19


def test_tile_range_and_bounds():
    zoom = auto_zoom(1000.0, SEOUL[0])
    x0, y0, x1, y1 = tile_range(*SEOUL, 1000.0, zoom)
    assert x0 <= x1 and y0 <= y1
    min_x, min_y, max_x, max_y = stitched_bounds_meters(*SEOUL, x0, y0, x1, y1, zoom)
    # The block must cover the requested radius around the origin.
    assert min_x <= -1000.0 <= 1000.0 <= max_x
    assert min_y <= -1000.0 <= 1000.0 <= max_y
    # And not be absurdly larger than needed (a few tiles of slack).
    slack = 3 * meters_per_pixel(SEOUL[0], zoom) * 256
    assert (max_x - min_x) < 2000.0 + 2 * slack
    assert (max_y - min_y) < 2000.0 + 2 * slack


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
