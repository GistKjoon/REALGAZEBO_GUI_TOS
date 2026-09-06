#!/usr/bin/env python3
"""Shared data models for task allocation."""

from dataclasses import dataclass, field
from typing import Any, Dict, List


@dataclass(frozen=True)
class Task:
    task_id: int
    x: float
    y: float
    z: float
    hold_s: float = 5.0
    priority: float = 1.0
    task_type: str = "visit"
    required_vehicle_type: str = ""
    # Time window in seconds from mission start; 0 = unbounded.
    earliest_s: float = 0.0
    latest_s: float = 0.0


@dataclass(frozen=True)
class VehicleInfo:
    vehicle_id: int
    vehicle_type: str
    spawn_x: float
    spawn_y: float
    spawn_z: float
    yaw: float = 0.0
    max_tasks: int = 0
    metadata: Dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class AllocationProblem:
    tasks: List[Task]
    vehicles: List[VehicleInfo]
    position_frame: str = "world_xy_local_z"
    metadata: Dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class AllocationResult:
    algorithm: str
    assignments: Dict[int, List[int]]
    score: float
    unassigned: List[int]
    meta: Dict[str, Any] = field(default_factory=dict)
