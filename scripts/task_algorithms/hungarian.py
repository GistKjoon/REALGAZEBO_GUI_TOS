#!/usr/bin/env python3
"""Batched Hungarian (LSAP) allocation plugin.

Runs scipy's optimal linear_sum_assignment in priority-ordered batches that
mirror the murdtap outer loop, so per-round assignments are optimal and the
result serves as an optimal-per-round reference for the other algorithms.
"""

import time

import numpy as np
from scipy.optimize import linear_sum_assignment

from task_algorithms.base import AllocationAlgorithm
from task_costs import (
    assignment_energy_cost,
    assignment_energy_feasible,
    route_score,
    task_matches_vehicle,
    vehicle_battery_fraction,
    xy_distance,
)
from task_models import AllocationResult

_INFEASIBLE_COST = 1e6
_ACCEPT_THRESHOLD = 1e5


class HungarianAlgorithm(AllocationAlgorithm):
    name = "hungarian"

    @classmethod
    def default_options(cls):
        return {
            "travel_weight": 1.0,
            "service_weight": 0.2,
            "priority_weight": 0.5,
            "required_type_bonus": 0.5,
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

        assignments = {int(vehicle.vehicle_id): [] for vehicle in problem.vehicles}
        capacities = {}
        for vehicle in problem.vehicles:
            vehicle_limit = max(0, int(getattr(vehicle, "max_tasks", 0)))
            global_limit = max(0, int(options.get("max_tasks_per_vehicle", 0)))
            if global_limit and vehicle_limit:
                capacities[int(vehicle.vehicle_id)] = min(global_limit, vehicle_limit)
            else:
                capacities[int(vehicle.vehicle_id)] = global_limit or vehicle_limit
        # 0 means unlimited: represent with len(tasks) for the batched loop.
        for vehicle_id in list(capacities.keys()):
            if capacities[vehicle_id] <= 0:
                capacities[vehicle_id] = max(1, len(problem.tasks))

        current_xy = {
            int(vehicle.vehicle_id): (float(vehicle.spawn_x), float(vehicle.spawn_y))
            for vehicle in problem.vehicles
        }
        energy_left = {
            int(vehicle.vehicle_id): vehicle_battery_fraction(vehicle)
            for vehicle in problem.vehicles
        }

        remaining = sorted(problem.tasks, key=lambda task: (-float(task.priority), int(task.task_id)))
        unassignable = []
        rounds = 0

        while remaining:
            active_vehicles = [vehicle for vehicle in problem.vehicles if capacities[int(vehicle.vehicle_id)] > 0]
            if not active_vehicles:
                break

            def pair_feasible(vehicle, task):
                if not task_matches_vehicle(vehicle, task):
                    return False
                vehicle_id = int(vehicle.vehicle_id)
                tail_x, tail_y = current_xy[vehicle_id]
                return assignment_energy_feasible(
                    vehicle, tail_x, tail_y, task, options,
                    battery_remaining=energy_left[vehicle_id],
                )

            # Type mismatches are permanent; energy blocks are tail-dependent
            # and may clear as vehicles move, so those tasks stay in `remaining`.
            compatible_remaining = []
            type_blocked = []
            for task in remaining:
                if not any(task_matches_vehicle(vehicle, task) for vehicle in active_vehicles):
                    type_blocked.append(task)
                elif any(pair_feasible(vehicle, task) for vehicle in active_vehicles):
                    compatible_remaining.append(task)

            if type_blocked:
                unassignable.extend(int(task.task_id) for task in type_blocked)
                blocked_ids = {int(task.task_id) for task in type_blocked}
                remaining = [task for task in remaining if int(task.task_id) not in blocked_ids]

            if not compatible_remaining:
                # No feasible pair anywhere and tails cannot move further.
                unassignable.extend(int(task.task_id) for task in remaining)
                remaining = []
                break

            compatible_remaining.sort(key=lambda task: (-float(task.priority), int(task.task_id)))
            batch_tasks = compatible_remaining[: len(active_vehicles)]
            batch_ids = {int(task.task_id) for task in batch_tasks}
            remaining = [task for task in remaining if int(task.task_id) not in batch_ids]

            n = len(active_vehicles)
            m = len(batch_tasks)
            C = np.full((n, m), _INFEASIBLE_COST, dtype=float)
            for i, vehicle in enumerate(active_vehicles):
                start_x, start_y = current_xy[int(vehicle.vehicle_id)]
                for j, task in enumerate(batch_tasks):
                    if not pair_feasible(vehicle, task):
                        continue
                    travel_cost = travel_weight * xy_distance(start_x, start_y, task.x, task.y)
                    service_cost = service_weight * max(0.0, float(task.hold_s))
                    priority_discount = priority_weight * max(0.0, float(task.priority))
                    C[i, j] = travel_cost + service_cost - priority_discount

            row_ind, col_ind = linear_sum_assignment(C)
            rounds += 1

            assigned_any = False
            assigned_ids = set()
            for i, j in zip(row_ind, col_ind):
                if float(C[i, j]) >= _ACCEPT_THRESHOLD:
                    continue
                vehicle = active_vehicles[int(i)]
                task = batch_tasks[int(j)]
                vehicle_id = int(vehicle.vehicle_id)
                assignments[vehicle_id].append(int(task.task_id))
                capacities[vehicle_id] = max(0, capacities[vehicle_id] - 1)
                if energy_left[vehicle_id] is not None:
                    tail_x, tail_y = current_xy[vehicle_id]
                    energy_left[vehicle_id] -= assignment_energy_cost(vehicle, tail_x, tail_y, task)
                current_xy[vehicle_id] = (float(task.x), float(task.y))
                assigned_ids.add(int(task.task_id))
                assigned_any = True

            requeued = [task for task in batch_tasks if int(task.task_id) not in assigned_ids]
            if not assigned_any:
                # No acceptable pair in the whole batch: drop it to guarantee progress.
                unassignable.extend(int(task.task_id) for task in requeued)
            else:
                remaining.extend(requeued)
                remaining.sort(key=lambda task: (-float(task.priority), int(task.task_id)))

        unassigned = sorted(set(unassignable + [int(task.task_id) for task in remaining]))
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
                "optimal_reference": True,
                "rounds": int(rounds),
            },
        )
