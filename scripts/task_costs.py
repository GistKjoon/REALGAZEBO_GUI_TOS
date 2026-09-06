#!/usr/bin/env python3
"""Shared cost helpers for task allocation algorithms."""

import math

# Battery fraction consumed per meter of travel, by vehicle type.
BATTERY_FRAC_PER_M = {
    "x500": 0.0008,
    "lc_62": 0.0008,
    "rover_ackermann": 0.0003,
    "boat": 0.0004,
}

# Battery fraction consumed per second of hover/hold, by vehicle type.
HOVER_FRAC_PER_S = {
    "x500": 0.0004,
    "lc_62": 0.0004,
}


def energy_required_fraction(vehicle_type, distance_m, hold_s):
    vtype = str(vehicle_type or "").strip()
    per_m = float(BATTERY_FRAC_PER_M.get(vtype, 0.0))
    per_s = float(HOVER_FRAC_PER_S.get(vtype, 0.0))
    return max(0.0, float(distance_m)) * per_m + max(0.0, float(hold_s)) * per_s


def vehicle_home_xy(vehicle):
    """The vehicle's true home (spawn) for the return leg. `spawn_x/y` on the
    problem may be the live position; runtime_spawn metadata keeps the home."""
    metadata = getattr(vehicle, "metadata", {}) or {}
    return (
        float(metadata.get("runtime_spawn_x", vehicle.spawn_x)),
        float(metadata.get("runtime_spawn_y", vehicle.spawn_y)),
    )


def vehicle_battery_fraction(vehicle):
    """Battery snapshot from metadata; None when unknown (PX4 reports -1)."""
    value = (getattr(vehicle, "metadata", {}) or {}).get("battery_remaining")
    if value is None:
        return None
    value = float(value)
    if value < 0.0:
        return None
    return value


def assignment_energy_cost(vehicle, tail_x, tail_y, task):
    """Energy committed by appending this task: leg to task + hold (no return)."""
    distance = xy_distance(tail_x, tail_y, task.x, task.y)
    return energy_required_fraction(vehicle.vehicle_type, distance, task.hold_s)


def route_energy_committed(vehicle, assigned_tasks, task_lookup):
    """Energy already committed along a route (legs + holds, no return leg)."""
    x, y = float(vehicle.spawn_x), float(vehicle.spawn_y)
    total = 0.0
    for task_id in assigned_tasks:
        task = task_lookup[int(task_id)]
        total += assignment_energy_cost(vehicle, x, y, task)
        x, y = float(task.x), float(task.y)
    return total


def assignment_energy_feasible(vehicle, tail_x, tail_y, task, options, battery_remaining=None):
    """Feasibility of appending `task` at the route tail.

    `battery_remaining` should be the REMAINING budget net of energy already
    committed to earlier legs/holds of the same route; when omitted it falls
    back to the raw metadata snapshot (correct only for an empty route).
    """
    if not options.get("energy_aware"):
        return True
    if battery_remaining is None:
        battery_remaining = vehicle_battery_fraction(vehicle)
    if battery_remaining is None:
        return True
    home_x, home_y = vehicle_home_xy(vehicle)
    energy = assignment_energy_cost(vehicle, tail_x, tail_y, task)
    return_energy = energy_required_fraction(
        vehicle.vehicle_type, xy_distance(task.x, task.y, home_x, home_y), 0.0
    )
    reserve = float(options.get("battery_reserve", 0.2))
    return float(battery_remaining) - energy - return_energy >= reserve


# Vehicle domain map for domain-level task requirements ("공중" matches any air type).
VEHICLE_DOMAINS = {
    "x500": "air",
    "lc_62": "air",
    "rover_ackermann": "ground",
    "boat": "water",
}
DOMAIN_ALIASES = {
    "공중": "air",
    "지상": "ground",
    "수상": "water",
    "air": "air",
    "ground": "ground",
    "water": "water",
}

# Nominal cruise speeds used for schedule/time-window estimates (m/s).
VEHICLE_SPEED_MPS = {
    "x500": 5.0,
    "lc_62": 5.0,
    "boat": 2.5,
    "rover_ackermann": 2.0,
}
DEFAULT_SPEED_MPS = 4.0


def vehicle_speed_mps(vehicle_type):
    return float(VEHICLE_SPEED_MPS.get(str(vehicle_type or "").strip(), DEFAULT_SPEED_MPS))


def task_matches_vehicle(vehicle, task):
    required = str(getattr(task, "required_vehicle_type", "") or "").strip()
    if not required:
        return True
    vehicle_type = str(getattr(vehicle, "vehicle_type", "")).strip()
    domain = DOMAIN_ALIASES.get(required)
    if domain is not None:
        return VEHICLE_DOMAINS.get(vehicle_type) == domain
    return vehicle_type == required


def path_schedule(vehicle, path):
    """Arrival times along a task path honoring earliest-start waits.

    Returns (arrival_times, feasible): feasible is False when any task's
    arrival exceeds its latest_s deadline (0/absent = unbounded).
    """
    speed = vehicle_speed_mps(getattr(vehicle, "vehicle_type", ""))
    x, y = float(vehicle.spawn_x), float(vehicle.spawn_y)
    t = 0.0
    arrivals = []
    feasible = True
    for task in path:
        t += xy_distance(x, y, task.x, task.y) / max(speed, 0.1)
        earliest = float(getattr(task, "earliest_s", 0.0) or 0.0)
        if earliest > 0.0 and t < earliest:
            t = earliest
        arrivals.append(t)
        latest = float(getattr(task, "latest_s", 0.0) or 0.0)
        if latest > 0.0 and t > latest:
            feasible = False
        t += max(0.0, float(task.hold_s))
        x, y = float(task.x), float(task.y)
    return arrivals, feasible


def xy_distance(x1, y1, x2, y2):
    return math.hypot(float(x2) - float(x1), float(y2) - float(y1))


def route_tail_xy(vehicle, assigned_tasks, task_lookup):
    if not assigned_tasks:
        return float(vehicle.spawn_x), float(vehicle.spawn_y)
    tail_task = task_lookup[int(assigned_tasks[-1])]
    return float(tail_task.x), float(tail_task.y)


def append_assignment_cost(vehicle, assigned_tasks, candidate_task, task_lookup, options):
    travel_weight = float(options.get("travel_weight", 1.0))
    service_weight = float(options.get("service_weight", 0.2))
    priority_weight = float(options.get("priority_weight", 0.5))
    required_type_bonus = float(options.get("required_type_bonus", 0.0))

    if not task_matches_vehicle(vehicle, candidate_task):
        return math.inf

    tail_x, tail_y = route_tail_xy(vehicle, assigned_tasks, task_lookup)
    if options.get("energy_aware"):
        battery = vehicle_battery_fraction(vehicle)
        if battery is not None:
            battery -= route_energy_committed(vehicle, assigned_tasks, task_lookup)
        if not assignment_energy_feasible(
            vehicle, tail_x, tail_y, candidate_task, options, battery_remaining=battery
        ):
            return math.inf

    travel_cost = travel_weight * xy_distance(tail_x, tail_y, candidate_task.x, candidate_task.y)
    service_cost = service_weight * max(0.0, float(candidate_task.hold_s))
    priority_bonus = priority_weight * max(0.0, float(candidate_task.priority))

    bonus = priority_bonus
    if str(candidate_task.required_vehicle_type or "").strip():
        bonus += required_type_bonus

    return travel_cost + service_cost - bonus


def route_score(problem, assignments, options):
    task_lookup = {int(task.task_id): task for task in problem.tasks}
    total = 0.0
    travel_weight = float(options.get("travel_weight", 1.0))
    service_weight = float(options.get("service_weight", 0.2))
    priority_weight = float(options.get("priority_weight", 0.5))
    for vehicle in problem.vehicles:
        assigned = assignments.get(int(vehicle.vehicle_id), [])
        current_x = float(vehicle.spawn_x)
        current_y = float(vehicle.spawn_y)
        for task_id in assigned:
            task = task_lookup[int(task_id)]
            total += travel_weight * xy_distance(current_x, current_y, task.x, task.y)
            total += service_weight * max(0.0, float(task.hold_s))
            total -= priority_weight * max(0.0, float(task.priority))
            current_x = float(task.x)
            current_y = float(task.y)
    return total
