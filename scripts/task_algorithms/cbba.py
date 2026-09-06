#!/usr/bin/env python3
"""CBBA-style bundle allocation (sequential greedy with best-position insertion).

Synchronous CBBA with central conflict resolution provably converges to the
same assignment as the sequential greedy algorithm (Choi, Brunet & How 2009),
so this plugin computes that solution directly: repeatedly commit the globally
best (vehicle, task, insertion position) triple until nothing feasible remains.
Unlike the tail-append auction, tasks may be inserted anywhere in a route,
which is what removes the one-task-per-round batching penalty MURDTAP pays.
"""

import math
import time

from task_algorithms.base import AllocationAlgorithm
from task_costs import (
    energy_required_fraction,
    path_schedule,
    route_score,
    task_matches_vehicle,
    vehicle_battery_fraction,
    vehicle_home_xy,
    xy_distance,
)
from task_models import AllocationResult


class CbbaAlgorithm(AllocationAlgorithm):
    name = "cbba"

    @classmethod
    def default_options(cls):
        return {
            "travel_weight": 1.0,
            "service_weight": 0.2,
            "priority_weight": 0.5,
            "max_tasks_per_vehicle": 0,
            "energy_aware": False,
            "battery_reserve": 0.2,
        }

    def solve(self, problem, options=None):
        start_time = time.perf_counter()
        options = dict(self.default_options(), **(options or {}))
        travel_weight = float(options.get("travel_weight", 1.0))
        service_weight = float(options.get("service_weight", 0.2))
        priority_weight = float(options.get("priority_weight", 0.5))
        energy_aware = bool(options.get("energy_aware"))
        reserve = float(options.get("battery_reserve", 0.2))
        global_limit = max(0, int(options.get("max_tasks_per_vehicle", 0)))

        paths = {int(v.vehicle_id): [] for v in problem.vehicles}
        capacities = {}
        for vehicle in problem.vehicles:
            vehicle_limit = max(0, int(getattr(vehicle, "max_tasks", 0)))
            if global_limit and vehicle_limit:
                capacities[int(vehicle.vehicle_id)] = min(global_limit, vehicle_limit)
            else:
                capacities[int(vehicle.vehicle_id)] = global_limit or vehicle_limit
        for vehicle_id in capacities:
            if capacities[vehicle_id] <= 0:
                capacities[vehicle_id] = len(problem.tasks)

        def route_energy(vehicle, path):
            """Legs from the start position through the path plus holds; no return."""
            x, y = float(vehicle.spawn_x), float(vehicle.spawn_y)
            total = 0.0
            for task in path:
                total += energy_required_fraction(
                    vehicle.vehicle_type, xy_distance(x, y, task.x, task.y), task.hold_s
                )
                x, y = float(task.x), float(task.y)
            return total, (x, y)

        def insertion_marginal(vehicle, path, task, position):
            prev_x, prev_y = (float(vehicle.spawn_x), float(vehicle.spawn_y))
            if position > 0:
                prev_x, prev_y = float(path[position - 1].x), float(path[position - 1].y)
            delta_travel = xy_distance(prev_x, prev_y, task.x, task.y)
            if position < len(path):
                next_task = path[position]
                delta_travel += xy_distance(task.x, task.y, next_task.x, next_task.y)
                delta_travel -= xy_distance(prev_x, prev_y, next_task.x, next_task.y)
            return (
                travel_weight * delta_travel
                + service_weight * max(0.0, float(task.hold_s))
                - priority_weight * max(0.0, float(task.priority))
            )

        def insertion_feasible(vehicle, path, task, position):
            new_path = path[:position] + [task] + path[position:]
            # Time windows: the whole schedule (including displaced tasks) must
            # still meet every latest_s deadline.
            _arrivals, window_ok = path_schedule(vehicle, new_path)
            if not window_ok:
                return False
            if not energy_aware:
                return True
            battery = vehicle_battery_fraction(vehicle)
            if battery is None:
                return True
            used, (tail_x, tail_y) = route_energy(vehicle, new_path)
            home_x, home_y = vehicle_home_xy(vehicle)
            back = energy_required_fraction(
                vehicle.vehicle_type, xy_distance(tail_x, tail_y, home_x, home_y), 0.0
            )
            return battery - used - back >= reserve

        remaining = {int(task.task_id): task for task in problem.tasks}
        rounds = 0
        while remaining:
            best = None
            for vehicle in problem.vehicles:
                vehicle_id = int(vehicle.vehicle_id)
                path = paths[vehicle_id]
                if len(path) >= capacities[vehicle_id]:
                    continue
                for task in remaining.values():
                    if not task_matches_vehicle(vehicle, task):
                        continue
                    for position in range(len(path) + 1):
                        marginal = insertion_marginal(vehicle, path, task, position)
                        candidate = (marginal, vehicle_id, int(task.task_id), position)
                        if (best is None or candidate < best) and insertion_feasible(
                            vehicle, path, task, position
                        ):
                            best = candidate
            if best is None:
                break
            _marginal, vehicle_id, task_id, position = best
            paths[vehicle_id].insert(position, remaining.pop(task_id))
            rounds += 1

        assignments = {
            vehicle_id: [int(task.task_id) for task in path] for vehicle_id, path in paths.items()
        }
        unassigned = sorted(remaining.keys())
        score = route_score(problem, assignments, options)
        elapsed_ms = (time.perf_counter() - start_time) * 1000.0
        return AllocationResult(
            algorithm=self.name,
            assignments=assignments,
            score=float(score),
            unassigned=unassigned,
            meta={
                "runtime_ms": round(elapsed_ms, 3),
                "assigned_task_count": sum(len(v) for v in assignments.values()),
                "unassigned_task_count": len(unassigned),
                "vehicle_count": len(problem.vehicles),
                "task_count": len(problem.tasks),
                "consensus_rounds": int(rounds),
                "bundle_insertion": True,
            },
        )
