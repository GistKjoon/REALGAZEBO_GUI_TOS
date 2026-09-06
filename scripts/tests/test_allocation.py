#!/usr/bin/env python3
"""Allocation regression tests: energy budgets, domains, time windows.

Run: python3 scripts/tests/test_allocation.py  (no Gazebo/ROS required)
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from task_models import AllocationProblem, Task, VehicleInfo
from task_algorithms.registry import get_algorithm, list_algorithm_names
from task_costs import path_schedule, route_energy_committed, vehicle_battery_fraction

ALGORITHMS = ("auction", "cbba", "murdtap", "hungarian")
ENERGY_OPTS = {"energy_aware": True, "battery_reserve": 0.2, "priority_weight": 0.0, "service_weight": 0.0}


def test_registry_roster():
    names = list_algorithm_names()
    for name in ALGORITHMS:
        assert name in names, f"{name} missing from registry: {names}"


def test_cumulative_energy_budget():
    """A ping-pong route must not exceed battery even though each single leg fits."""
    vehicle = VehicleInfo(1, "x500", 0.0, 0.0, 0.0, metadata={"battery_remaining": 1.0})
    tasks = [
        Task(1, 400.0, 0.0, 10.0, hold_s=0.0),
        Task(2, 0.0, 0.0, 10.0, hold_s=0.0),
        Task(3, 400.0, 0.0, 10.0, hold_s=0.0),
        Task(4, 0.0, 0.0, 10.0, hold_s=0.0),
    ]
    problem = AllocationProblem(tasks=tasks, vehicles=[vehicle])
    lookup = {t.task_id: t for t in tasks}
    for name in ALGORITHMS:
        result = get_algorithm(name).solve(problem, dict(ENERGY_OPTS))
        committed = route_energy_committed(vehicle, result.assignments[1], lookup)
        budget = vehicle_battery_fraction(vehicle) - 0.2
        assert committed <= budget + 1e-9, f"{name}: committed {committed:.3f} > budget {budget:.3f}"


def test_infeasible_task_rejected_cleanly():
    vehicle = VehicleInfo(1, "x500", 0.0, 0.0, 0.0, metadata={"battery_remaining": 0.5})
    tasks = [
        Task(10, 180.0, 0.0, 10.0, hold_s=0.0, priority=1.0),
        Task(20, 250.0, 0.0, 10.0, hold_s=0.0, priority=3.0),
    ]
    problem = AllocationProblem(tasks=tasks, vehicles=[vehicle])
    for name in ALGORITHMS:
        result = get_algorithm(name).solve(problem, dict(ENERGY_OPTS))
        assert 10 in result.assignments[1], f"{name}: feasible task dropped"
        assert 20 in result.unassigned, f"{name}: infeasible task not rejected"


def test_unknown_battery_and_type_matching():
    drone = VehicleInfo(1, "x500", 0.0, 0.0, 0.0, metadata={"battery_remaining": None})
    rover = VehicleInfo(2, "rover_ackermann", 0.0, -10.0, 0.0, metadata={"battery_remaining": 0.9})
    tasks = [
        Task(1, 30.0, 0.0, 10.0, hold_s=2.0),
        Task(2, 5.0, -12.0, 0.0, hold_s=2.0, required_vehicle_type="rover_ackermann"),
    ]
    problem = AllocationProblem(tasks=tasks, vehicles=[drone, rover])
    for name in ALGORITHMS:
        result = get_algorithm(name).solve(problem, dict(ENERGY_OPTS))
        assigned = sorted(t for ids in result.assignments.values() for t in ids)
        assert assigned == [1, 2], f"{name}: {result.assignments}"
        assert 2 in result.assignments[2], f"{name}: typed task left the rover"


def test_domain_matching():
    drone = VehicleInfo(1, "x500", 0.0, 0.0, 0.0)
    rover = VehicleInfo(2, "rover_ackermann", 50.0, 0.0, 0.0)
    tasks = [Task(1, 5.0, 0.0, 0.0, hold_s=2.0, required_vehicle_type="지상")]
    problem = AllocationProblem(tasks=tasks, vehicles=[drone, rover])
    for name in ALGORITHMS:
        result = get_algorithm(name).solve(problem, {})
        assert result.assignments[2] == [1], f"{name}: domain task must go to rover"


def test_cbba_time_windows():
    vehicle = VehicleInfo(1, "x500", 0.0, 0.0, 0.0)
    near = Task(1, 10.0, 0.0, 10.0, hold_s=20.0)
    deadline = Task(2, 50.0, 0.0, 10.0, hold_s=2.0, latest_s=15.0)
    result = get_algorithm("cbba").solve(AllocationProblem(tasks=[near, deadline], vehicles=[vehicle]), {})
    order = result.assignments[1]
    assert order and order[0] == 2, f"deadline task must be first: {order}"
    assert 1 in order and not result.unassigned
    _arrivals, feasible = path_schedule(vehicle, [deadline, near])
    assert feasible

    impossible = Task(3, 500.0, 0.0, 10.0, hold_s=1.0, latest_s=5.0)
    result2 = get_algorithm("cbba").solve(AllocationProblem(tasks=[impossible], vehicles=[vehicle]), {})
    assert result2.unassigned == [3]


def test_hungarian_reference_metadata():
    vehicle = VehicleInfo(1, "x500", 0.0, 0.0, 0.0)
    tasks = [Task(i, 10.0 * i, 0.0, 10.0) for i in range(1, 4)]
    result = get_algorithm("hungarian").solve(AllocationProblem(tasks=tasks, vehicles=[vehicle]), {})
    assert result.meta.get("optimal_reference") is True
    assert sorted(t for ids in result.assignments.values() for t in ids) == [1, 2, 3]


def test_murdtap_instrumentation():
    vehicles = [VehicleInfo(i, "x500", 0.0, -10.0 * i, 0.0) for i in (1, 2)]
    tasks = [Task(i, 15.0 * i, 5.0, 10.0) for i in range(1, 5)]
    result = get_algorithm("murdtap").solve(
        AllocationProblem(tasks=tasks, vehicles=vehicles), {"adaptive_rho": True}
    )
    rounds = result.meta.get("round_debug") or []
    assert rounds, "round_debug missing"
    assert "residual_history" in rounds[0]
    assert "fractional_rows" in rounds[0]
    assert math.isfinite(float(rounds[0].get("rho_final", 0.0)))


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
