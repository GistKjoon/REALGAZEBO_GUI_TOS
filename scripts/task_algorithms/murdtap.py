#!/usr/bin/env python3
"""Basic fixed-rho MURDTAP allocation plugin.

This adapts the user's MURDTAP reference implementation into the current
allocation framework:

- RL path excluded
- Boyd residual-balancing path excluded
- fixed-rho MURD core only

The original solver is naturally a one-task-per-agent consensus assignment.
To fit the current multi-task allocation model, this plugin runs the solver in
priority-ordered batches:

- each round selects up to `len(active_vehicles)` remaining tasks
- MURDTAP solves one assignment round for those tasks
- assigned tasks are removed
- vehicle positions are updated to the task they received
- vehicles continue in later rounds until capacity is exhausted
"""

from __future__ import annotations

import math
import time
from typing import Dict, List, Optional, Tuple

import numpy as np

from task_algorithms.base import AllocationAlgorithm
from task_costs import (
    assignment_energy_cost,
    assignment_energy_feasible,
    task_matches_vehicle,
    vehicle_battery_fraction,
    xy_distance,
)
from task_models import AllocationResult


def _build_adjacency(
    n: int,
    topology: str,
    rng: Optional[np.random.Generator] = None,
    p_erdos: float = 0.3,
) -> np.ndarray:
    if n <= 1:
        return np.zeros((n, n), dtype=int)

    topo = str(topology).lower().strip()
    A = np.zeros((n, n), dtype=int)

    if topo in ("fully", "complete"):
        A[:] = 1
        np.fill_diagonal(A, 0)
        return A

    if topo in ("ring", "cycle"):
        for i in range(n):
            A[i, (i - 1) % n] = 1
            A[i, (i + 1) % n] = 1
        return A

    if topo in ("line", "path"):
        for i in range(n - 1):
            A[i, i + 1] = 1
            A[i + 1, i] = 1
        return A

    if topo in ("erdos", "er", "erdos-renyi", "erdos_renyi"):
        if rng is None:
            rng = np.random.default_rng()
        for i in range(n):
            for j in range(i + 1, n):
                if float(rng.random()) < float(p_erdos):
                    A[i, j] = 1
                    A[j, i] = 1
        # Force connectivity with a simple random spanning chain.
        perm = rng.permutation(n)
        for k in range(n - 1):
            i = int(perm[k])
            j = int(perm[k + 1])
            A[i, j] = 1
            A[j, i] = 1
        return A

    raise ValueError(f"Unknown topology={topology!r}")


def _edge_list_from_adj(A: np.ndarray) -> List[Tuple[int, int]]:
    n = A.shape[0]
    edges = []
    for i in range(n):
        for j in range(i + 1, n):
            if A[i, j] == 1:
                edges.append((i, j))
    return edges


def _neighbors_from_adj(A: np.ndarray) -> List[List[int]]:
    return [list(np.where(A[i] == 1)[0]) for i in range(A.shape[0])]


def _solve_proc33_y_lambda(
    y_i_k: np.ndarray,
    y_neighbors_k: List[np.ndarray],
    r_i_k: np.ndarray,
    c_i: np.ndarray,
    rho: float,
    n_total: int,
    bisect_iters: int = 60,
) -> Tuple[np.ndarray, float]:
    d = len(y_neighbors_k)
    if d <= 0:
        raise ValueError("Isolated node not supported.")

    z_sum = 0.5 * (d * y_i_k + np.sum(y_neighbors_k, axis=0))
    b = (1.0 / float(n_total)) * np.ones_like(y_i_k) - r_i_k + 2.0 * float(rho) * z_sum
    y_uncon = b / (2.0 * float(rho) * float(d))

    lam_low = float(-np.min(c_i))

    def y_from_lambda(lam: float) -> np.ndarray:
        upper = c_i + float(lam)
        return np.minimum(np.maximum(y_uncon, 0.0), upper)

    def dJ(lam: float) -> float:
        upper = c_i + float(lam)
        eps = 1e-12
        active = (y_uncon > upper + eps)
        return float(np.sum(b[active] - 2.0 * float(rho) * float(d) * (c_i[active] + float(lam))) - 1.0)

    if dJ(lam_low) <= 0.0:
        return y_from_lambda(lam_low), lam_low

    lam_high = lam_low + 1.0
    for _ in range(80):
        if dJ(lam_high) < 0.0:
            break
        lam_high = lam_low + (lam_high - lam_low) * 2.0

    lo = lam_low
    hi = lam_high
    for _ in range(int(bisect_iters)):
        mid = 0.5 * (lo + hi)
        if dJ(mid) > 0.0:
            lo = mid
        else:
            hi = mid

    lam_star = 0.5 * (lo + hi)
    return y_from_lambda(lam_star), lam_star


def _murd_one_step(
    y: np.ndarray,
    r: np.ndarray,
    C: np.ndarray,
    neigh: List[List[int]],
    rho_k: float,
) -> Tuple[np.ndarray, np.ndarray]:
    n, _m = y.shape
    y_prev = y.copy()
    y_next = np.zeros_like(y_prev)

    for i in range(n):
        y_neighbors = [y_prev[j] for j in neigh[i]]
        yi, _lam = _solve_proc33_y_lambda(y_prev[i], y_neighbors, r[i], C[i], rho_k, n)
        y_next[i] = yi

    r_next = r.copy()
    for i in range(n):
        acc = np.zeros_like(r[i], dtype=float)
        for j in neigh[i]:
            acc += (y_next[i] - y_next[j])
        r_next[i] = r_next[i] + float(rho_k) * acc

    return y_next, r_next


def _residual_zavg(y: np.ndarray, y_prev: np.ndarray, rho: float, edges: List[Tuple[int, int]]) -> Tuple[float, float]:
    rp2 = 0.0
    rd2 = 0.0
    for (i, j) in edges:
        dij = y[i] - y[j]
        rp2 += float(np.sum(dij * dij))
        z_now = 0.5 * (y[i] + y[j])
        z_prev = 0.5 * (y_prev[i] + y_prev[j])
        dz = z_now - z_prev
        rd2 += float(np.sum(dz * dz))
    rp = math.sqrt(rp2)
    rd = float(rho) * math.sqrt(rd2)
    return float(rp), float(rd)


def _stopping_thresholds(
    y: np.ndarray,
    r: np.ndarray,
    num_edges: int,
    eps_abs: float,
    eps_rel: float,
) -> Tuple[float, float]:
    m = y.shape[1]
    y_norm = float(np.linalg.norm(y))
    r_norm = float(np.linalg.norm(r))
    scale = math.sqrt(max(int(num_edges), 1) * int(m))
    eps_pri = scale * float(eps_abs) + float(eps_rel) * y_norm
    eps_dual = scale * float(eps_abs) + float(eps_rel) * r_norm
    return float(eps_pri), float(eps_dual)


def _project_capped_simplex(
    v: np.ndarray,
    z: float = 1.0,
    lo: float = 0.0,
    hi: float = 1.0,
    bisect_iters: int = 80,
) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    tau_low = float(np.min(v - float(hi)))
    tau_high = float(np.max(v - float(lo)))

    def S(tau: float) -> float:
        return float(np.sum(np.clip(v - float(tau), float(lo), float(hi))))

    if S(tau_low) < float(z):
        x = np.clip(v - tau_low, float(lo), float(hi))
        s = float(np.sum(x))
        return x * (float(z) / s) if s > 0 else np.ones_like(v) * (float(z) / len(v))

    if S(tau_high) > float(z):
        x = np.clip(v - tau_high, float(lo), float(hi))
        s = float(np.sum(x))
        return x * (float(z) / s) if s > 0 else np.ones_like(v) * (float(z) / len(v))

    lo_tau = tau_low
    hi_tau = tau_high
    for _ in range(int(bisect_iters)):
        mid = 0.5 * (lo_tau + hi_tau)
        if S(mid) > float(z):
            lo_tau = mid
        else:
            hi_tau = mid
    tau = 0.5 * (lo_tau + hi_tau)
    return np.clip(v - tau, float(lo), float(hi))


def _recover_X_eq39(
    C: np.ndarray,
    y: np.ndarray,
    r: np.ndarray,
    neigh: List[List[int]],
    rho_use: float,
) -> np.ndarray:
    n, m = C.shape
    X = np.zeros((n, m), dtype=float)
    one_over_n = 1.0 / float(n)

    for i in range(n):
        d = len(neigh[i])
        if d <= 0:
            e = np.zeros((m,), dtype=float)
            e[int(np.argmin(C[i]))] = 1.0
            X[i] = e
            continue

        sum_yi_yj = np.zeros((m,), dtype=float)
        for j in neigh[i]:
            sum_yi_yj += (y[i] + y[j])

        kappa = one_over_n * np.ones((m,), dtype=float) - r[i] + float(rho_use) * sum_yi_yj
        v = kappa - 2.0 * float(rho_use) * float(d) * C[i]
        X[i] = _project_capped_simplex(v, z=1.0, lo=0.0, hi=1.0)

    return X


def _run_murd_fixed(
    C: np.ndarray,
    edges: List[Tuple[int, int]],
    neigh: List[List[int]],
    eps_abs: float,
    eps_rel: float,
    max_iters: int,
    min_iters_before_check: int,
    rho_fixed: float,
    adaptive_rho: bool = False,
    residual_history_cap: int = 400,
) -> Tuple[np.ndarray, Dict[str, float]]:
    n, m = C.shape
    if n == 1:
        Xc = np.zeros((1, m), dtype=float)
        Xc[0, int(np.argmin(C[0]))] = 1.0
        return Xc, {
            "converged": True,
            "rp_last": 0.0,
            "rd_last": 0.0,
            "iterations": 1,
            "residual_history": [],
            "rho_final": float(rho_fixed),
            "fractional_rows": 0,
        }

    y = np.zeros((n, m), dtype=float)
    r = np.zeros((n, m), dtype=float)
    converged = False
    rp_last = 0.0
    rd_last = 0.0
    iterations = 0
    rho = float(rho_fixed)
    rho_used = rho
    history_cap = max(1, int(residual_history_cap))
    residual_history = []

    for k in range(int(max_iters)):
        iterations = k + 1
        rho_used = rho
        y_new, r_new = _murd_one_step(y, r, C, neigh, rho)
        rp_k, rd_k = _residual_zavg(y_new, y, rho, edges)
        rp_last = float(rp_k)
        rd_last = float(rd_k)
        residual_history.append((float(rp_k), float(rd_k)))
        if len(residual_history) > history_cap:
            # Keep every 2nd sample when the cap is exceeded.
            residual_history = residual_history[::2]

        eps_pri, eps_dual = _stopping_thresholds(y_new, r_new, len(edges), eps_abs, eps_rel)
        y, r = y_new, r_new
        if (k + 1) >= int(min_iters_before_check) and (rp_k <= eps_pri) and (rd_k <= eps_dual):
            converged = True
            break

        if adaptive_rho:
            # Heuristic residual-balancing scheme on unscaled residuals
            # (no dual rescaling): double rho when primal dominates,
            # halve when dual dominates.
            if rp_k > 10.0 * rd_k:
                rho *= 2.0
            elif rd_k > 10.0 * rp_k:
                rho /= 2.0

    # Recover with the rho that produced the final y/r, not a post-break update.
    Xc = _recover_X_eq39(C, y, r, neigh, rho_used)
    fractional_rows = int(np.sum(np.max(Xc, axis=1) < 0.9)) if Xc.size else 0
    meta = {
        "converged": bool(converged),
        "rp_last": float(rp_last),
        "rd_last": float(rd_last),
        "iterations": int(iterations),
        "residual_history": residual_history,
        "rho_final": float(rho_used),
        "fractional_rows": fractional_rows,
    }
    return Xc, meta


def _build_cost_matrix(
    active_vehicles,
    batch_tasks,
    current_xy: Dict[int, Tuple[float, float]],
    options: Dict[str, float],
    energy_left=None,
) -> Tuple[np.ndarray, np.ndarray]:
    n = len(active_vehicles)
    m = len(batch_tasks)
    C = np.zeros((n, m), dtype=float)
    compatibility = np.zeros((n, m), dtype=bool)
    energy_left = energy_left or {}

    travel_weight = float(options.get("travel_weight", 1.0))
    service_weight = float(options.get("service_weight", 0.2))
    priority_weight = float(options.get("priority_weight", 0.5))
    incompatibility_penalty = float(options.get("incompatibility_penalty", 1e6))

    for i, vehicle in enumerate(active_vehicles):
        start_x, start_y = current_xy[int(vehicle.vehicle_id)]
        for j, task in enumerate(batch_tasks):
            compatible = task_matches_vehicle(vehicle, task)
            if compatible and not assignment_energy_feasible(
                vehicle, start_x, start_y, task, options,
                battery_remaining=energy_left.get(int(vehicle.vehicle_id)),
            ):
                # Energy-infeasible pairs are masked like type-incompatible ones.
                compatible = False
            compatibility[i, j] = compatible
            if not compatible:
                C[i, j] = incompatibility_penalty
                continue
            travel_cost = travel_weight * xy_distance(start_x, start_y, task.x, task.y)
            service_cost = service_weight * max(0.0, float(task.hold_s))
            priority_discount = priority_weight * max(0.0, float(task.priority))
            C[i, j] = travel_cost + service_cost - priority_discount

    min_cost = float(np.min(C))
    if min_cost <= 0.0:
        C = C - min_cost + 1e-6
    return C, compatibility


def _select_unique_batch_assignments(
    Xc: np.ndarray,
    C: np.ndarray,
    active_vehicles,
    batch_tasks,
    compatibility: np.ndarray,
) -> Tuple[List[Tuple[int, int]], List[int]]:
    # Greedy unique task coverage using the relaxed X solution as the primary
    # score, then cost as a tiebreaker. One vehicle gets at most one task per round.
    candidates = []
    for i, vehicle in enumerate(active_vehicles):
        for j, task in enumerate(batch_tasks):
            if not compatibility[i, j]:
                continue
            candidates.append((
                -float(Xc[i, j]),
                float(C[i, j]),
                int(vehicle.vehicle_id),
                int(task.task_id),
            ))
    candidates.sort()

    used_vehicles = set()
    used_tasks = set()
    selected = []
    for _neg_x, _cost, vehicle_id, task_id in candidates:
        if vehicle_id in used_vehicles or task_id in used_tasks:
            continue
        used_vehicles.add(vehicle_id)
        used_tasks.add(task_id)
        selected.append((vehicle_id, task_id))

    uncovered = [int(task.task_id) for task in batch_tasks if int(task.task_id) not in used_tasks]
    return selected, uncovered


class MurdtapAlgorithm(AllocationAlgorithm):
    name = "murdtap"

    @classmethod
    def default_options(cls):
        return {
            "travel_weight": 1.0,
            "service_weight": 0.2,
            "priority_weight": 0.5,
            "max_tasks_per_vehicle": 0,
            "rho_fixed": 2.0,
            "eps_abs": 1e-4,
            "eps_rel": 1e-3,
            "max_iters": 2000,
            "min_iters_before_check": 0,
            "topology": "fully",
            "p_erdos": 0.3,
            "seed": 1,
            "task_order": "priority_desc",
            "batch_selection": "priority_desc",
            "incompatibility_penalty": 1e6,
            "adaptive_rho": False,
            "energy_aware": False,
            "battery_reserve": 0.2,
            "residual_history_cap": 400,
        }

    def solve(self, problem, options=None):
        start_time = time.perf_counter()
        options = dict(self.default_options(), **(options or {}))
        rng = np.random.default_rng(int(options.get("seed", 1)))

        task_order = str(options.get("task_order", "priority_desc")).strip().lower()
        if task_order == "id_asc":
            ordered_tasks = sorted(problem.tasks, key=lambda task: int(task.task_id))
        else:
            ordered_tasks = sorted(problem.tasks, key=lambda task: (-float(task.priority), int(task.task_id)))

        assignments = {int(vehicle.vehicle_id): [] for vehicle in problem.vehicles}
        capacities = {}
        for vehicle in problem.vehicles:
            vehicle_limit = max(0, int(getattr(vehicle, "max_tasks", 0)))
            global_limit = max(0, int(options.get("max_tasks_per_vehicle", 0)))
            if global_limit and vehicle_limit:
                capacities[int(vehicle.vehicle_id)] = min(global_limit, vehicle_limit)
            else:
                capacities[int(vehicle.vehicle_id)] = global_limit or vehicle_limit

        # 0 means unlimited. For the batched loop, represent unlimited with len(tasks).
        for vehicle_id in list(capacities.keys()):
            if capacities[vehicle_id] <= 0:
                capacities[vehicle_id] = max(1, len(ordered_tasks))

        current_xy = {
            int(vehicle.vehicle_id): (float(vehicle.spawn_x), float(vehicle.spawn_y))
            for vehicle in problem.vehicles
        }
        energy_left = {
            int(vehicle.vehicle_id): vehicle_battery_fraction(vehicle)
            for vehicle in problem.vehicles
        }
        vehicles_by_id = {int(vehicle.vehicle_id): vehicle for vehicle in problem.vehicles}

        remaining = list(ordered_tasks)
        unassignable = []
        total_murd_rounds = 0
        total_iterations = 0
        total_uncovered_batches = 0
        murdtap_debug = []

        while remaining:
            active_vehicles = [vehicle for vehicle in problem.vehicles if capacities[int(vehicle.vehicle_id)] > 0]
            if not active_vehicles:
                break

            compatible_remaining = []
            permanently_blocked = []
            for task in remaining:
                if any(task_matches_vehicle(vehicle, task) for vehicle in active_vehicles):
                    compatible_remaining.append(task)
                else:
                    permanently_blocked.append(task)

            if permanently_blocked:
                unassignable.extend(int(task.task_id) for task in permanently_blocked)
                blocked_ids = {int(task.task_id) for task in permanently_blocked}
                remaining = [task for task in remaining if int(task.task_id) not in blocked_ids]
                if not remaining:
                    break

            if not compatible_remaining:
                break

            if options.get("energy_aware"):
                # Energy blocks are tail-dependent: keep infeasible-now tasks out of
                # the batch (they may clear as vehicles move) instead of dropping them.
                def task_energy_possible(task):
                    for vehicle in active_vehicles:
                        vid = int(vehicle.vehicle_id)
                        if not task_matches_vehicle(vehicle, task):
                            continue
                        tail_x, tail_y = current_xy[vid]
                        if assignment_energy_feasible(
                            vehicle, tail_x, tail_y, task, options,
                            battery_remaining=energy_left[vid],
                        ):
                            return True
                    return False

                feasible_now = [task for task in compatible_remaining if task_energy_possible(task)]
                if not feasible_now:
                    # No assignment can happen, so tails cannot move: drop for real.
                    dropped_ids = {int(task.task_id) for task in compatible_remaining}
                    unassignable.extend(sorted(dropped_ids))
                    remaining = [task for task in remaining if int(task.task_id) not in dropped_ids]
                    continue
                compatible_remaining = feasible_now

            compatible_remaining.sort(key=lambda task: (-float(task.priority), int(task.task_id)))
            batch_size = min(len(active_vehicles), len(compatible_remaining))
            batch_tasks = compatible_remaining[:batch_size]
            remaining_ids = {int(task.task_id) for task in batch_tasks}
            remaining = [task for task in remaining if int(task.task_id) not in remaining_ids]

            C, compatibility = _build_cost_matrix(
                active_vehicles, batch_tasks, current_xy, options, energy_left=energy_left
            )
            adjacency = _build_adjacency(
                len(active_vehicles),
                str(options.get("topology", "fully")),
                rng=rng,
                p_erdos=float(options.get("p_erdos", 0.3)),
            )
            edges = _edge_list_from_adj(adjacency)
            neigh = _neighbors_from_adj(adjacency)

            Xc, round_meta = _run_murd_fixed(
                C=C,
                edges=edges,
                neigh=neigh,
                eps_abs=float(options.get("eps_abs", 1e-4)),
                eps_rel=float(options.get("eps_rel", 1e-3)),
                max_iters=int(options.get("max_iters", 2000)),
                min_iters_before_check=int(options.get("min_iters_before_check", 0)),
                rho_fixed=float(options.get("rho_fixed", 2.0)),
                adaptive_rho=bool(options.get("adaptive_rho", False)),
                residual_history_cap=int(options.get("residual_history_cap", 400)),
            )
            total_murd_rounds += 1
            total_iterations += int(round_meta.get("iterations", 0))
            selected, uncovered = _select_unique_batch_assignments(Xc, C, active_vehicles, batch_tasks, compatibility)
            total_uncovered_batches += len(uncovered)

            if not selected:
                # Conservative fallback: assign the single best compatible pair.
                fallback = None
                for i, vehicle in enumerate(active_vehicles):
                    for j, task in enumerate(batch_tasks):
                        if not compatibility[i, j]:
                            continue
                        candidate = (float(C[i, j]), int(vehicle.vehicle_id), int(task.task_id))
                        if fallback is None or candidate < fallback:
                            fallback = candidate
                if fallback is not None:
                    _cost, vehicle_id, task_id = fallback
                    selected = [(vehicle_id, task_id)]
                    uncovered = [int(task.task_id) for task in batch_tasks if int(task.task_id) != int(task_id)]
                else:
                    # No feasible pair at all (e.g. every pair masked by the
                    # energy filter): drop the batch to guarantee progress.
                    unassignable.extend(int(task.task_id) for task in batch_tasks)
                    continue

            selected_task_ids = {int(task_id) for _vehicle_id, task_id in selected}
            for task_id in uncovered:
                if int(task_id) not in selected_task_ids:
                    task = next((task for task in batch_tasks if int(task.task_id) == int(task_id)), None)
                    if task is not None:
                        remaining.append(task)

            task_by_id = {int(task.task_id): task for task in batch_tasks}
            for vehicle_id, task_id in selected:
                task = task_by_id[int(task_id)]
                assignments[int(vehicle_id)].append(int(task_id))
                capacities[int(vehicle_id)] = max(0, int(capacities[int(vehicle_id)]) - 1)
                if energy_left.get(int(vehicle_id)) is not None:
                    tail_x, tail_y = current_xy[int(vehicle_id)]
                    energy_left[int(vehicle_id)] -= assignment_energy_cost(
                        vehicles_by_id[int(vehicle_id)], tail_x, tail_y, task
                    )
                current_xy[int(vehicle_id)] = (float(task.x), float(task.y))

            murdtap_debug.append({
                "batch_task_ids": [int(task.task_id) for task in batch_tasks],
                "selected": [(int(vehicle_id), int(task_id)) for vehicle_id, task_id in selected],
                "uncovered": [int(task_id) for task_id in uncovered],
                "iterations": int(round_meta.get("iterations", 0)),
                "converged": bool(round_meta.get("converged", False)),
                "rp_last": float(round_meta.get("rp_last", 0.0)),
                "rd_last": float(round_meta.get("rd_last", 0.0)),
                "residual_history": list(round_meta.get("residual_history", [])),
                "rho_final": float(round_meta.get("rho_final", float(options.get("rho_fixed", 2.0)))),
                "fractional_rows": int(round_meta.get("fractional_rows", 0)),
            })

            # Keep remaining task order stable.
            if task_order == "id_asc":
                remaining.sort(key=lambda task: int(task.task_id))
            else:
                remaining.sort(key=lambda task: (-float(task.priority), int(task.task_id)))

        unassigned = sorted(set(unassignable + [int(task.task_id) for task in remaining]))

        total_cost = 0.0
        for vehicle in problem.vehicles:
            start_x = float(vehicle.spawn_x)
            start_y = float(vehicle.spawn_y)
            current_x = start_x
            current_y = start_y
            task_lookup = {int(task.task_id): task for task in problem.tasks}
            for task_id in assignments[int(vehicle.vehicle_id)]:
                task = task_lookup[int(task_id)]
                total_cost += xy_distance(current_x, current_y, task.x, task.y)
                total_cost += float(options.get("service_weight", 0.2)) * max(0.0, float(task.hold_s))
                total_cost -= float(options.get("priority_weight", 0.5)) * max(0.0, float(task.priority))
                current_x = float(task.x)
                current_y = float(task.y)

        elapsed_ms = (time.perf_counter() - start_time) * 1000.0
        return AllocationResult(
            algorithm=self.name,
            assignments=assignments,
            score=float(total_cost),
            unassigned=unassigned,
            meta={
                "runtime_ms": round(elapsed_ms, 3),
                "assigned_task_count": sum(len(v) for v in assignments.values()),
                "unassigned_task_count": len(unassigned),
                "vehicle_count": len(problem.vehicles),
                "task_count": len(problem.tasks),
                "murd_rounds": total_murd_rounds,
                "iterations_total": int(total_iterations),
                "batch_uncovered_requeues": total_uncovered_batches,
                "topology": str(options.get("topology", "fully")),
                "rho_fixed": float(options.get("rho_fixed", 2.0)),
                "adaptive_rho": bool(options.get("adaptive_rho", False)),
                "round_debug": murdtap_debug,
            },
        )
