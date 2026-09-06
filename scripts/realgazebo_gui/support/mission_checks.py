#!/usr/bin/env python3
"""Preflight checks and simple metrics for allocation scenarios."""

import math
from statistics import pstdev


def distance_xy(a_x, a_y, b_x, b_y):
    return math.hypot(float(a_x) - float(b_x), float(a_y) - float(b_y))


def task_lookup(tasks):
    return {int(task["task_id"]): task for task in tasks}


def validate_task_set(tasks, min_spacing=1.0):
    warnings = []
    errors = []
    seen = set()
    tasks = list(tasks or [])
    for task in tasks:
        task_id = int(task.get("task_id", 0))
        if task_id in seen:
            errors.append(f"T{task_id}: 작업 ID가 중복되었습니다.")
        seen.add(task_id)
        if float(task.get("hold_s", 0.0)) <= 0.0:
            errors.append(f"T{task_id}: 유지 시간이 0보다 커야 합니다.")
        if float(task.get("z", 0.0)) < 0.0:
            errors.append(f"T{task_id}: Z 값은 0 이상이어야 합니다.")

    for left_index, left in enumerate(tasks):
        for right in tasks[left_index + 1 :]:
            dist = distance_xy(left["x"], left["y"], right["x"], right["y"])
            if dist < float(min_spacing):
                warnings.append(
                    f"T{left['task_id']}와 T{right['task_id']}가 {dist:.2f}m로 가깝습니다."
                )
    return errors, warnings


def allocation_metrics(problem, result, speed_mps=5.0):
    task_by_id = {int(task.task_id): task for task in problem.tasks}
    total_distance = 0.0
    route_times = {}
    task_counts = []

    for vehicle in problem.vehicles:
        x = float(vehicle.spawn_x)
        y = float(vehicle.spawn_y)
        route_distance = 0.0
        route_time = 0.0
        assigned = list(result.assignments.get(int(vehicle.vehicle_id), []))
        task_counts.append(len(assigned))
        for task_id in assigned:
            task = task_by_id[int(task_id)]
            leg = distance_xy(x, y, task.x, task.y)
            route_distance += leg
            route_time += (leg / max(float(speed_mps), 0.1)) + max(float(task.hold_s), 0.0)
            x = float(task.x)
            y = float(task.y)
        total_distance += route_distance
        route_times[int(vehicle.vehicle_id)] = route_time

    makespan = max(route_times.values()) if route_times else 0.0
    load_spread = pstdev(task_counts) if len(task_counts) > 1 else 0.0
    return {
        "total_distance_m": total_distance,
        "estimated_makespan_s": makespan,
        "load_spread": load_spread,
        "route_times": route_times,
        "task_counts": task_counts,
    }


def allocation_conflict_warnings(problem, result, min_separation=2.0, time_window_s=3.0, speed_mps=5.0):
    task_by_id = {int(task.task_id): task for task in problem.tasks}
    visits = []
    for vehicle in problem.vehicles:
        x = float(vehicle.spawn_x)
        y = float(vehicle.spawn_y)
        elapsed = 0.0
        for task_id in result.assignments.get(int(vehicle.vehicle_id), []):
            task = task_by_id[int(task_id)]
            leg = distance_xy(x, y, task.x, task.y)
            arrival = elapsed + (leg / max(float(speed_mps), 0.1))
            depart = arrival + max(float(task.hold_s), 0.0)
            visits.append(
                {
                    "vehicle_id": int(vehicle.vehicle_id),
                    "task_id": int(task.task_id),
                    "x": float(task.x),
                    "y": float(task.y),
                    "arrival": arrival,
                    "depart": depart,
                }
            )
            x = float(task.x)
            y = float(task.y)
            elapsed = depart

    warnings = []
    for left_index, left in enumerate(visits):
        for right in visits[left_index + 1 :]:
            if left["vehicle_id"] == right["vehicle_id"]:
                continue
            dist = distance_xy(left["x"], left["y"], right["x"], right["y"])
            time_gap = abs(left["arrival"] - right["arrival"])
            if dist < float(min_separation) and time_gap < float(time_window_s):
                warnings.append(
                    "vehicle{lv}/T{lt}와 vehicle{rv}/T{rt}가 "
                    "{dist:.2f}m, {gap:.1f}s 차이로 충돌 가능성이 있습니다.".format(
                        lv=left["vehicle_id"],
                        lt=left["task_id"],
                        rv=right["vehicle_id"],
                        rt=right["task_id"],
                        dist=dist,
                        gap=time_gap,
                    )
                )
    return warnings

