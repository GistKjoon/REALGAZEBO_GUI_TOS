#!/usr/bin/env python3
"""Scenario persistence helpers for the RealGazebo GUI."""

import json
from datetime import datetime, timezone

try:
    from realgazebo_gui.support.zones import normalize_zone
except ImportError:
    from support.zones import normalize_zone


SCENARIO_VERSION = 1


def build_scenario_payload(
    *,
    registry,
    tasks,
    algorithm,
    max_tasks,
    options_text,
    vehicle_states,
    zones=None,
):
    return {
        "schema": "realgazebo_gui_scenario",
        "version": SCENARIO_VERSION,
        "saved_at": datetime.now(timezone.utc).isoformat(),
        "registry": {str(k): v for k, v in sorted((registry or {}).items())},
        "tasks": list(tasks or []),
        "zones": [dict(zone) for zone in (zones or [])],
        "allocation": {
            "algorithm": str(algorithm or ""),
            "max_tasks_per_vehicle": int(max_tasks or 0),
            "options_text": str(options_text or "{}"),
            "vehicle_states": {str(k): str(v) for k, v in sorted((vehicle_states or {}).items())},
        },
    }


def normalize_scenario_payload(payload):
    if not isinstance(payload, dict):
        raise ValueError("Scenario file must contain a JSON object.")
    if payload.get("schema") != "realgazebo_gui_scenario":
        raise ValueError("Not a RealGazebo GUI scenario file.")

    registry = {}
    for vehicle_id, entry in (payload.get("registry") or {}).items():
        vid = int(vehicle_id)
        registry[vid] = {
            "vehicle_id": vid,
            "model_index": int(entry.get("model_index", vid - 1)),
            "vehicle_type": str(entry.get("vehicle_type", "unknown")),
            "spawn_x": float(entry.get("spawn_x", 0.0)),
            "spawn_y": float(entry.get("spawn_y", 0.0)),
            "spawn_z": float(entry.get("spawn_z", 0.0)),
            "yaw": float(entry.get("yaw", 0.0)),
        }

    tasks = []
    for task in payload.get("tasks") or []:
        tasks.append(
            {
                "task_id": int(task.get("task_id", 0)),
                "x": float(task.get("x", 0.0)),
                "y": float(task.get("y", 0.0)),
                "z": float(task.get("z", 0.0)),
                "hold_s": float(task.get("hold_s", 5.0)),
                "priority": float(task.get("priority", 1.0)),
                "earliest_s": float(task.get("earliest_s", 0.0)),
                "latest_s": float(task.get("latest_s", 0.0)),
                "task_type": str(task.get("task_type", "visit")),
                "required_vehicle_type": str(task.get("required_vehicle_type", "")),
                "status": str(task.get("status", "pending")),
            }
        )

    zones = []
    for zone in payload.get("zones") or []:
        normalized = normalize_zone(zone, fallback_id=len(zones) + 1)
        if normalized is not None:
            zones.append(normalized)

    allocation = payload.get("allocation") or {}
    vehicle_states = {
        int(vehicle_id): str(status)
        for vehicle_id, status in (allocation.get("vehicle_states") or {}).items()
    }
    return {
        "registry": registry,
        "tasks": tasks,
        "zones": zones,
        "algorithm": str(allocation.get("algorithm", "")),
        "max_tasks_per_vehicle": int(allocation.get("max_tasks_per_vehicle", 0)),
        "options_text": str(allocation.get("options_text", "{}")),
        "vehicle_states": vehicle_states,
    }


def save_scenario(path, payload):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, ensure_ascii=False)
    return path


def load_scenario(path):
    with open(path, "r", encoding="utf-8") as f:
        return normalize_scenario_payload(json.load(f))

