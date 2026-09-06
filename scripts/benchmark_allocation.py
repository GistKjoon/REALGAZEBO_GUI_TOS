#!/usr/bin/env python3
"""Headless benchmark CLI for task allocation algorithms.

Runs registered allocation algorithms on randomly generated instances and
reports per-run metrics (CSV) plus an aggregate summary table. No GUI/ROS
imports; safe to run from a bare shell.

Example:
    python3 scripts/benchmark_allocation.py --vehicles 3 --tasks 8 --instances 3 --energy-aware
"""

import argparse
import csv
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from task_models import AllocationProblem, Task, VehicleInfo  # noqa: E402
from task_costs import route_score  # noqa: E402
from task_algorithms.registry import get_algorithm, list_algorithm_names  # noqa: E402

try:
    # Pure math/statistics module (no PyQt imports); reuse the GUI's metric model.
    from realgazebo_gui.support.mission_checks import allocation_metrics
except Exception:
    import math
    from statistics import pstdev

    def allocation_metrics(problem, result, speed_mps=5.0):
        # Fallback reimplementation of realgazebo_gui/support/mission_checks.py.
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
                leg = math.hypot(float(task.x) - x, float(task.y) - y)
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


# Uniform scoring options so every algorithm's result is route_score-comparable.
SCORE_OPTIONS = {
    "travel_weight": 1.0,
    "service_weight": 0.2,
    "priority_weight": 0.5,
}

CSV_FIELDS = [
    "vehicles",
    "tasks",
    "instance",
    "algorithm",
    "energy_aware",
    "score",
    "runtime_ms",
    "assigned",
    "unassigned",
    "load_spread",
    "makespan_s",
    "gap_pct",
    "iterations_total",
    "murd_rounds",
]


def parse_int_list(text):
    values = []
    for chunk in str(text).split(","):
        chunk = chunk.strip()
        if not chunk:
            continue
        value = int(chunk)
        if value <= 0:
            raise argparse.ArgumentTypeError(f"values must be positive integers: {text!r}")
        values.append(value)
    if not values:
        raise argparse.ArgumentTypeError(f"empty list: {text!r}")
    return values


def generate_problem(v_count, t_count, seed, instance_index, energy_aware):
    # String seeding keeps instances reproducible across runs and platforms.
    rng = random.Random(f"bench-{seed}-v{v_count}-t{t_count}-i{instance_index}")
    vehicles = []
    for i in range(int(v_count)):
        metadata = {}
        if energy_aware:
            metadata["battery_remaining"] = rng.uniform(0.3, 1.0)
        vehicles.append(
            VehicleInfo(
                vehicle_id=i + 1,
                vehicle_type="x500",
                spawn_x=0.0,
                spawn_y=-10.0 * i,
                spawn_z=0.0,
                metadata=metadata,
            )
        )
    tasks = []
    for j in range(int(t_count)):
        tasks.append(
            Task(
                task_id=j + 1,
                x=rng.uniform(-50.0, 50.0),
                y=rng.uniform(-50.0, 50.0),
                z=10.0,
                hold_s=rng.uniform(3.0, 8.0),
                priority=float(rng.randint(1, 3)),
            )
        )
    return AllocationProblem(tasks=tasks, vehicles=vehicles)


def run_single(algorithm_name, problem, energy_aware):
    algorithm = get_algorithm(algorithm_name)
    options = {}
    if energy_aware:
        options["energy_aware"] = True
    started = time.perf_counter()
    result = algorithm.solve(problem, options)
    measured_ms = (time.perf_counter() - started) * 1000.0
    runtime_ms = float(result.meta.get("runtime_ms", measured_ms))
    score = float(route_score(problem, result.assignments, SCORE_OPTIONS))
    metrics = allocation_metrics(problem, result)
    row = {
        "algorithm": algorithm_name,
        "energy_aware": int(bool(energy_aware)),
        "score": round(score, 3),
        "runtime_ms": round(runtime_ms, 3),
        "assigned": sum(len(v) for v in result.assignments.values()),
        "unassigned": len(result.unassigned),
        "load_spread": round(float(metrics.get("load_spread", 0.0)), 4),
        "makespan_s": round(float(metrics.get("estimated_makespan_s", 0.0)), 2),
        "gap_pct": "",
        "iterations_total": "",
        "murd_rounds": "",
    }
    if algorithm_name == "murdtap":
        row["iterations_total"] = int(result.meta.get("iterations_total", 0))
        row["murd_rounds"] = int(result.meta.get("murd_rounds", 0))
    return row


def mean(values):
    values = [float(v) for v in values]
    return sum(values) / len(values) if values else 0.0


def print_summary(rows, algorithms):
    header = (
        f"{'vehicles':>8} {'tasks':>6} {'algorithm':<12} "
        f"{'mean_score':>12} {'mean_gap_pct':>12} {'mean_runtime_ms':>16}"
    )
    print()
    print("Summary (mean over instances):")
    print(header)
    print("-" * len(header))
    cells = sorted({(row["vehicles"], row["tasks"]) for row in rows})
    for v_count, t_count in cells:
        for name in algorithms:
            cell_rows = [
                row
                for row in rows
                if row["vehicles"] == v_count and row["tasks"] == t_count and row["algorithm"] == name
            ]
            if not cell_rows:
                continue
            mean_score = mean([row["score"] for row in cell_rows])
            gaps = [row["gap_pct"] for row in cell_rows if row["gap_pct"] != ""]
            mean_gap = f"{mean(gaps):.2f}" if gaps else "n/a"
            mean_runtime = mean([row["runtime_ms"] for row in cell_rows])
            print(
                f"{v_count:>8} {t_count:>6} {name:<12} "
                f"{mean_score:>12.3f} {mean_gap:>12} {mean_runtime:>16.3f}"
            )
    print()


def main(argv=None):
    parser = argparse.ArgumentParser(description="Headless benchmark for task allocation algorithms.")
    parser.add_argument("--vehicles", type=parse_int_list, default=[2, 4], metavar="N,N",
                        help="comma list of vehicle counts (default: 2,4)")
    parser.add_argument("--tasks", type=parse_int_list, default=[5, 10, 20], metavar="N,N",
                        help="comma list of task counts (default: 5,10,20)")
    parser.add_argument("--instances", type=int, default=10, help="instances per cell (default: 10)")
    parser.add_argument("--seed", type=int, default=1, help="base random seed (default: 1)")
    parser.add_argument("--algorithms", default="", metavar="A,B",
                        help="comma list of algorithms (default: all registered)")
    parser.add_argument("--out", default="benchmark_results.csv", help="CSV output path")
    parser.add_argument("--energy-aware", action="store_true",
                        help="enable energy-aware filtering and random battery levels")
    args = parser.parse_args(argv)

    registered = list_algorithm_names()
    if args.algorithms.strip():
        algorithms = [name.strip() for name in args.algorithms.split(",") if name.strip()]
        unknown = [name for name in algorithms if name not in registered]
        if unknown:
            parser.error(f"unknown algorithm(s): {', '.join(unknown)} (registered: {', '.join(registered)})")
    else:
        algorithms = registered

    if args.instances <= 0:
        parser.error("--instances must be positive")

    has_hungarian = "hungarian" in algorithms
    rows = []
    failures = []

    for v_count in args.vehicles:
        for t_count in args.tasks:
            for instance_index in range(args.instances):
                problem = generate_problem(v_count, t_count, args.seed, instance_index, args.energy_aware)
                instance_rows = []
                for name in algorithms:
                    try:
                        row = run_single(name, problem, args.energy_aware)
                    except Exception as e:
                        failures.append(f"{name} v={v_count} t={t_count} i={instance_index}: {e}")
                        continue
                    row.update({"vehicles": v_count, "tasks": t_count, "instance": instance_index})
                    instance_rows.append(row)
                if has_hungarian:
                    hungarian_score = next(
                        (row["score"] for row in instance_rows if row["algorithm"] == "hungarian"), None
                    )
                    if hungarian_score is not None:
                        for row in instance_rows:
                            gap = (row["score"] - hungarian_score) / max(abs(hungarian_score), 1e-9) * 100.0
                            row["gap_pct"] = round(gap, 3)
                rows.extend(instance_rows)

    out_path = os.path.abspath(args.out)
    with open(out_path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_FIELDS)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)

    print(f"Wrote {len(rows)} rows to {out_path}")
    if failures:
        print("Failures:")
        for line in failures:
            print(f"  {line}")
    print_summary(rows, algorithms)
    return 0


if __name__ == "__main__":
    sys.exit(main())
