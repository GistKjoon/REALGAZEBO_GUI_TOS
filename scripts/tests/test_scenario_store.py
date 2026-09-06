#!/usr/bin/env python3
"""Scenario save/load round-trip tests (zones, time windows, vehicle states)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from realgazebo_gui.support.scenario_store import build_scenario_payload, normalize_scenario_payload


def _payload():
    return build_scenario_payload(
        registry={1: {"vehicle_id": 1, "model_index": 0, "vehicle_type": "x500",
                      "spawn_x": 1.0, "spawn_y": 2.0, "spawn_z": 3.0, "yaw": 0.5}},
        tasks=[{"task_id": 7, "x": 10.0, "y": -4.0, "z": 8.0, "hold_s": 6.0, "priority": 2.0,
                "earliest_s": 30.0, "latest_s": 90.0, "required_vehicle_type": "공중", "status": "assigned"}],
        algorithm="cbba",
        max_tasks=3,
        options_text='{"travel_weight": 1.0}',
        vehicle_states={1: "stale", 2: "failed"},
        zones=[
            {"zone_id": 4, "kind": "keep_out", "points": [[0, 0], [5, 0], [5, 5]]},
            {"zone_id": 5, "kind": "keep_in", "shape": "circle", "center": [10, -5],
             "radius": 12.5, "name": "작전권", "min_alt": 0.0, "max_alt": 60.0, "enabled": False},
        ],
    )


def test_roundtrip_core_fields():
    data = normalize_scenario_payload(_payload())
    assert data["algorithm"] == "cbba" and data["max_tasks_per_vehicle"] == 3
    assert data["registry"][1]["vehicle_type"] == "x500"
    assert data["vehicle_states"] == {1: "stale", 2: "failed"}


def test_roundtrip_task_v2_fields():
    task = normalize_scenario_payload(_payload())["tasks"][0]
    assert task["earliest_s"] == 30.0 and task["latest_s"] == 90.0
    assert task["required_vehicle_type"] == "공중" and task["status"] == "assigned"


def test_roundtrip_zones():
    zones = normalize_scenario_payload(_payload())["zones"]
    assert len(zones) == 2
    assert zones[0]["kind"] == "keep_out" and len(zones[0]["points"]) == 3
    assert zones[0]["shape"] == "polygon" and zones[0]["enabled"] is True
    circle = zones[1]
    assert circle["shape"] == "circle" and circle["radius"] == 12.5
    assert circle["name"] == "작전권" and circle["max_alt"] == 60.0 and circle["enabled"] is False


def test_degenerate_zone_dropped():
    payload = _payload()
    payload["zones"].append({"zone_id": 9, "kind": "keep_in", "points": [[0, 0], [1, 1]]})
    zones = normalize_scenario_payload(payload)["zones"]
    assert all(z["zone_id"] != 9 for z in zones), "2-point zone must be dropped"


def test_rejects_foreign_schema():
    try:
        normalize_scenario_payload({"schema": "something_else"})
    except ValueError:
        return
    raise AssertionError("foreign schema must raise ValueError")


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
