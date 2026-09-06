#!/usr/bin/env python3
"""Centralized greedy auction baseline for task allocation."""

import time

from task_costs import append_assignment_cost, route_score
from task_models import AllocationResult
from task_algorithms.base import AllocationAlgorithm


class AuctionAlgorithm(AllocationAlgorithm):
    name = "auction"

    @classmethod
    def default_options(cls):
        return {
            "travel_weight": 1.0,
            "service_weight": 0.2,
            "priority_weight": 0.5,
            "required_type_bonus": 0.5,
            "max_tasks_per_vehicle": 0,
            "task_order": "priority_desc",
        }

    def solve(self, problem, options=None):
        start_time = time.perf_counter()
        options = dict(self.default_options(), **(options or {}))

        task_lookup = {int(task.task_id): task for task in problem.tasks}
        assignments = {int(vehicle.vehicle_id): [] for vehicle in problem.vehicles}
        unassigned = []

        max_tasks = max(0, int(options.get("max_tasks_per_vehicle", 0)))
        task_order = str(options.get("task_order", "priority_desc")).strip().lower()

        tasks = list(problem.tasks)
        if task_order == "id_asc":
            tasks.sort(key=lambda task: (int(task.task_id),))
        else:
            tasks.sort(key=lambda task: (-float(task.priority), int(task.task_id)))

        # Repeated greedy passes: a task infeasible now (e.g. energy from the
        # current route tail) may become feasible after other assignments move
        # the tail, so retry pending tasks while any pass makes progress.
        pending = tasks
        while pending:
            progress = False
            next_pending = []
            for task in pending:
                best_choice = None
                for vehicle in problem.vehicles:
                    assigned = assignments[int(vehicle.vehicle_id)]
                    vehicle_limit = max(0, int(getattr(vehicle, "max_tasks", 0)))
                    effective_limit = 0
                    if max_tasks and vehicle_limit:
                        effective_limit = min(max_tasks, vehicle_limit)
                    else:
                        effective_limit = max_tasks or vehicle_limit
                    if effective_limit and len(assigned) >= effective_limit:
                        continue
                    bid = append_assignment_cost(vehicle, assigned, task, task_lookup, options)
                    if bid == float("inf"):
                        continue
                    candidate = (float(bid), int(vehicle.vehicle_id))
                    if best_choice is None or candidate < best_choice:
                        best_choice = candidate

                if best_choice is None:
                    next_pending.append(task)
                    continue

                _bid, winner_vehicle_id = best_choice
                assignments[winner_vehicle_id].append(int(task.task_id))
                progress = True

            if not progress:
                unassigned.extend(int(task.task_id) for task in next_pending)
                break
            pending = next_pending

        elapsed_ms = (time.perf_counter() - start_time) * 1000.0
        score = route_score(problem, assignments, options)
        return AllocationResult(
            algorithm=self.name,
            assignments=assignments,
            score=float(score),
            unassigned=sorted(unassigned),
            meta={
                "runtime_ms": round(elapsed_ms, 3),
                "assigned_task_count": sum(len(v) for v in assignments.values()),
                "unassigned_task_count": len(unassigned),
                "vehicle_count": len(problem.vehicles),
                "task_count": len(problem.tasks),
            },
        )
