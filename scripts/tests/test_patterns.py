#!/usr/bin/env python3
"""Pattern and team-play generator tests."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from episode_patterns import (
    build_area_search_play,
    build_circle_waypoints,
    build_converge_play,
    build_figure8_waypoints,
    build_perimeter_patrol_play,
    pattern_names_for_vehicle,
)


def test_pattern_roster_per_vehicle():
    assert "circle" in pattern_names_for_vehicle("x500")
    assert pattern_names_for_vehicle("rover_ackermann") == ["forward_backward"]


def test_circle_waypoints_shape():
    waypoints = build_circle_waypoints(0.0, 0.0, 5.0, 10.0, 8, 1, 1.0)
    assert len(waypoints) == 8
    for step in waypoints:
        radius = math.hypot(step["x"], step["y"])
        assert abs(radius - 10.0) < 1e-6
        assert step["mode"] == "position" and step["z"] == 5.0


def test_figure8_lap_count():
    assert len(build_figure8_waypoints(0, 0, 5.0, 8.0, 12, 2, 0.5)) == 24


def test_area_search_covers_bounds_and_splits():
    episodes = build_area_search_play(0, 0, 40, 20, 5.0, 5.0, 2.0, [1, 2])
    assert set(episodes) == {1, 2}
    xs = [s["x"] for steps in episodes.values() for s in steps]
    ys = [s["y"] for steps in episodes.values() for s in steps]
    assert min(xs) == -20 and max(xs) == 20
    assert min(ys) == -10 and max(ys) == 10
    ids_1 = {(s["x"], s["y"]) for s in episodes[1]}
    ids_2 = {(s["x"], s["y"]) for s in episodes[2]}
    assert not (ids_1 & ids_2), "vehicles must not share strip endpoints"


def test_area_search_never_leaves_idle_vehicles():
    # 4 strips over 3 vehicles: the balanced split must give everyone work.
    episodes = build_area_search_play(0, 0, 40, 15, 5.0, 5.0, 2.0, [1, 2, 3])
    assert set(episodes) == {1, 2, 3}, f"idle vehicle in {sorted(episodes)}"


def test_perimeter_patrol_offsets():
    episodes = build_perimeter_patrol_play(0, 0, 30, 30, 5.0, 1.0, 2, [1, 2])
    assert all(len(steps) == 8 for steps in episodes.values())
    assert (episodes[1][0]["x"], episodes[1][0]["y"]) != (episodes[2][0]["x"], episodes[2][0]["y"])


def test_converge_ring():
    episodes = build_converge_play(10, 10, 5.0, 8.0, 3.0, [1, 2, 3])
    assert len(episodes) == 3
    for steps in episodes.values():
        assert len(steps) == 1
        assert abs(math.hypot(steps[0]["x"] - 10, steps[0]["y"] - 10) - 8.0) < 1e-6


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
