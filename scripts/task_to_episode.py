#!/usr/bin/env python3
"""Convert allocation results into episode_runner-compatible episodes."""


def build_episodes_from_allocation(problem, result):
    task_lookup = {int(task.task_id): task for task in problem.tasks}
    vehicle_lookup = {int(vehicle.vehicle_id): vehicle for vehicle in problem.vehicles}
    episodes = {}
    runtime_registry = {}

    for vehicle_id, task_ids in sorted(result.assignments.items()):
        if not task_ids:
            continue
        vehicle = vehicle_lookup[int(vehicle_id)]
        runtime_spawn_x = float(vehicle.metadata.get("runtime_spawn_x", vehicle.spawn_x))
        runtime_spawn_y = float(vehicle.metadata.get("runtime_spawn_y", vehicle.spawn_y))
        runtime_spawn_z = float(vehicle.metadata.get("runtime_spawn_z", vehicle.spawn_z))
        runtime_registry[int(vehicle_id)] = {
            "vehicle_id": int(vehicle.vehicle_id),
            "model_index": int(vehicle.metadata.get("model_index", int(vehicle.vehicle_id) - 1)),
            "vehicle_type": str(vehicle.vehicle_type),
            "spawn_x": runtime_spawn_x,
            "spawn_y": runtime_spawn_y,
            "spawn_z": runtime_spawn_z,
            "yaw": float(vehicle.yaw),
        }

        steps = []
        for task_id in task_ids:
            task = task_lookup[int(task_id)]
            steps.append({
                "mode": "position",
                "x": float(task.x),
                "y": float(task.y),
                "z": float(task.z),
                "yaw": 0.0,
                "hold": max(0.1, float(task.hold_s)),
                "speed": 0.0,
                "steering": 0.0,
            })
        episodes[int(vehicle_id)] = steps

    return {
        "position_frame": "world_xy_local_z",
        "vehicles": episodes,
        "vehicle_registry": runtime_registry,
    }
