#!/usr/bin/env python3
"""Helpers for persisting and loading the latest spawned vehicle manifest."""

import json
import os


DEFAULT_SPAWN_MANIFEST_PATH = "/tmp/realgazebo_spawn_manifest.json"


def build_spawn_manifest(vehicle_entries):
    """Normalize a list of vehicle entries into the persisted manifest format."""
    vehicles = {}
    for entry in vehicle_entries:
        vehicle_id = int(entry["vehicle_id"])
        vehicles[str(vehicle_id)] = {
            "vehicle_id": vehicle_id,
            "model_index": int(entry.get("model_index", vehicle_id - 1)),
            "vehicle_type": str(entry.get("vehicle_type", "unknown")),
            "spawn_x": float(entry.get("spawn_x", 0.0)),
            "spawn_y": float(entry.get("spawn_y", 0.0)),
            "spawn_z": float(entry.get("spawn_z", 0.0)),
            "yaw": float(entry.get("yaw", 0.0)),
        }
    return {"vehicles": vehicles}


def write_spawn_manifest(vehicle_entries, path=DEFAULT_SPAWN_MANIFEST_PATH):
    data = build_spawn_manifest(vehicle_entries)
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    return path


def load_spawn_manifest(path=DEFAULT_SPAWN_MANIFEST_PATH):
    if not os.path.exists(path):
        return {}
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    vehicles = {}
    for vehicle_id, entry in data.get("vehicles", {}).items():
        vid = int(vehicle_id)
        vehicles[vid] = {
            "vehicle_id": vid,
            "model_index": int(entry.get("model_index", vid - 1)),
            "vehicle_type": str(entry.get("vehicle_type", "unknown")),
            "spawn_x": float(entry.get("spawn_x", 0.0)),
            "spawn_y": float(entry.get("spawn_y", 0.0)),
            "spawn_z": float(entry.get("spawn_z", 0.0)),
            "yaw": float(entry.get("yaw", 0.0)),
        }
    return vehicles
