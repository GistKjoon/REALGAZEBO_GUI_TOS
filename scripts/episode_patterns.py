#!/usr/bin/env python3
"""Pattern generators for the custom episode editor."""

import math


PATTERN_NAMES = ["hover", "circle", "line", "rectangle", "figure_8", "forward_backward"]
AERIAL_TYPES = {"x500", "lc_62", "boat"}
ROVER_TYPES = {"rover_ackermann"}
AERIAL_PATTERNS = ["hover", "circle", "line", "rectangle", "figure_8"]
ROVER_PATTERNS = ["forward_backward"]


def pattern_names_for_vehicle(vehicle_type):
    if vehicle_type in ROVER_TYPES:
        return list(ROVER_PATTERNS)
    if vehicle_type in AERIAL_TYPES:
        return list(AERIAL_PATTERNS)
    return list(PATTERN_NAMES)


def pattern_supported_for_vehicle(pattern_name, vehicle_type):
    return pattern_name in pattern_names_for_vehicle(vehicle_type)


def build_hover_waypoints(x, y, altitude, yaw, hold_s):
    return [{
        "mode": "position",
        "x": float(x),
        "y": float(y),
        "z": float(altitude),
        "yaw": float(yaw),
        "hold": float(hold_s),
        "speed": 0.0,
        "steering": 0.0,
    }]


def build_circle_waypoints(center_x, center_y, altitude, radius, points, laps, step_hold_s):
    points = max(4, int(points))
    laps = max(1, int(laps))
    radius = abs(float(radius))
    if radius <= 0.0:
        raise ValueError("Circle radius must be greater than zero.")

    waypoints = []
    total_points = points * laps
    for idx in range(total_points):
        theta = (2.0 * math.pi * idx) / float(points)
        x = float(center_x) + (radius * math.cos(theta))
        y = float(center_y) + (radius * math.sin(theta))
        waypoints.append({
            "mode": "position",
            "x": x,
            "y": y,
            "z": float(altitude),
            "yaw": float(theta + (math.pi * 0.5)),
            "hold": float(step_hold_s),
            "speed": 0.0,
            "steering": 0.0,
        })
    return waypoints


def build_line_waypoints(start_x, start_y, altitude, length, heading_rad, points, step_hold_s):
    points = max(2, int(points))
    length = abs(float(length))
    if length <= 0.0:
        raise ValueError("Line length must be greater than zero.")

    start_x = float(start_x)
    start_y = float(start_y)
    altitude = float(altitude)
    heading_rad = float(heading_rad)

    dx = math.cos(heading_rad)
    dy = math.sin(heading_rad)

    waypoints = []
    for idx in range(points):
        ratio = idx / float(points - 1)
        waypoints.append({
            "mode": "position",
            "x": start_x + (length * ratio * dx),
            "y": start_y + (length * ratio * dy),
            "z": altitude,
            "yaw": heading_rad,
            "hold": float(step_hold_s),
            "speed": 0.0,
            "steering": 0.0,
        })
    return waypoints


def build_rectangle_waypoints(start_x, start_y, altitude, width, height, heading_rad, laps, step_hold_s):
    width = abs(float(width))
    height = abs(float(height))
    laps = max(1, int(laps))
    if width <= 0.0 or height <= 0.0:
        raise ValueError("Rectangle width and height must be greater than zero.")

    start_x = float(start_x)
    start_y = float(start_y)
    altitude = float(altitude)
    heading_rad = float(heading_rad)

    fwd_x = math.cos(heading_rad)
    fwd_y = math.sin(heading_rad)
    side_heading = heading_rad + (math.pi * 0.5)
    side_x = math.cos(side_heading)
    side_y = math.sin(side_heading)

    corners = [
        (start_x, start_y, heading_rad),
        (start_x + (width * fwd_x), start_y + (width * fwd_y), heading_rad),
        (
            start_x + (width * fwd_x) + (height * side_x),
            start_y + (width * fwd_y) + (height * side_y),
            side_heading,
        ),
        (start_x + (height * side_x), start_y + (height * side_y), heading_rad + math.pi),
        (start_x, start_y, heading_rad - (math.pi * 0.5)),
    ]

    waypoints = []
    for _ in range(laps):
        for x, y, yaw in corners:
            waypoints.append({
                "mode": "position",
                "x": x,
                "y": y,
                "z": altitude,
                "yaw": float(yaw),
                "hold": float(step_hold_s),
                "speed": 0.0,
                "steering": 0.0,
            })
    return waypoints


def build_figure8_waypoints(center_x, center_y, altitude, radius, points, laps, step_hold_s):
    points = max(8, int(points))
    laps = max(1, int(laps))
    radius = abs(float(radius))
    if radius <= 0.0:
        raise ValueError("Figure-8 radius must be greater than zero.")

    center_x = float(center_x)
    center_y = float(center_y)
    altitude = float(altitude)

    total_points = points * laps
    waypoints = []
    for idx in range(total_points):
        t = (2.0 * math.pi * idx) / float(points)
        x = center_x + (radius * math.sin(t))
        y = center_y + (radius * math.sin(t) * math.cos(t))
        dx = radius * math.cos(t)
        dy = radius * (math.cos(t) * math.cos(t) - math.sin(t) * math.sin(t))
        yaw = math.atan2(dy, dx)
        waypoints.append({
            "mode": "position",
            "x": x,
            "y": y,
            "z": altitude,
            "yaw": float(yaw),
            "hold": float(step_hold_s),
            "speed": 0.0,
            "steering": 0.0,
        })
    return waypoints


def _position_step(x, y, z, yaw, hold_s):
    return {
        "mode": "position",
        "x": float(x),
        "y": float(y),
        "z": float(z),
        "yaw": float(yaw),
        "hold": float(hold_s),
        "speed": 0.0,
        "steering": 0.0,
    }


PLAY_NAMES = ["area_search", "perimeter_patrol", "converge"]


def build_area_search_play(center_x, center_y, width, height, altitude, strip_spacing, hold_s, vehicle_ids):
    """Lawnmower area coverage: strips are split contiguously among vehicles."""
    vehicle_ids = [int(v) for v in vehicle_ids]
    if not vehicle_ids:
        raise ValueError("At least one vehicle is required for a play.")
    width = abs(float(width))
    height = abs(float(height))
    strip_spacing = max(0.5, abs(float(strip_spacing)))
    if width <= 0.0 or height <= 0.0:
        raise ValueError("Search area width/height must be greater than zero.")

    left = float(center_x) - width / 2.0
    right = float(center_x) + width / 2.0
    bottom = float(center_y) - height / 2.0
    rows = max(2, int(round(height / strip_spacing)) + 1)
    step_y = height / float(rows - 1)

    strips = []
    for row in range(rows):
        y = bottom + row * step_y
        if row % 2 == 0:
            strips.append(((left, y), (right, y)))
        else:
            strips.append(((right, y), (left, y)))

    # Balanced contiguous split: the first (len % n) vehicles take one extra strip,
    # so every vehicle gets work whenever strips >= vehicles.
    episodes = {vid: [] for vid in vehicle_ids}
    base, extra = divmod(len(strips), len(vehicle_ids))
    cursor = 0
    for index, vid in enumerate(vehicle_ids):
        count = base + (1 if index < extra else 0)
        for start, end in strips[cursor:cursor + count]:
            heading = math.atan2(end[1] - start[1], end[0] - start[0])
            episodes[vid].append(_position_step(start[0], start[1], altitude, heading, hold_s))
            episodes[vid].append(_position_step(end[0], end[1], altitude, heading, hold_s))
        cursor += count
    return {vid: steps for vid, steps in episodes.items() if steps}


def build_perimeter_patrol_play(center_x, center_y, width, height, altitude, hold_s, laps, vehicle_ids):
    """Rectangle perimeter loop; each vehicle starts at a different corner."""
    vehicle_ids = [int(v) for v in vehicle_ids]
    if not vehicle_ids:
        raise ValueError("At least one vehicle is required for a play.")
    width = abs(float(width))
    height = abs(float(height))
    laps = max(1, int(laps))
    if width <= 0.0 or height <= 0.0:
        raise ValueError("Patrol width/height must be greater than zero.")

    half_w, half_h = width / 2.0, height / 2.0
    corners = [
        (float(center_x) - half_w, float(center_y) - half_h),
        (float(center_x) + half_w, float(center_y) - half_h),
        (float(center_x) + half_w, float(center_y) + half_h),
        (float(center_x) - half_w, float(center_y) + half_h),
    ]
    episodes = {}
    for index, vid in enumerate(vehicle_ids):
        offset = index % len(corners)
        loop = corners[offset:] + corners[:offset]
        steps = []
        for _ in range(laps):
            for cx, cy in loop:
                steps.append(_position_step(cx, cy, altitude, 0.0, hold_s))
        episodes[vid] = steps
    return episodes


def build_converge_play(center_x, center_y, altitude, radius, hold_s, vehicle_ids):
    """Simultaneous arrival: vehicles take evenly spaced points on a ring."""
    vehicle_ids = [int(v) for v in vehicle_ids]
    if not vehicle_ids:
        raise ValueError("At least one vehicle is required for a play.")
    radius = max(1.0, abs(float(radius)))
    episodes = {}
    for index, vid in enumerate(vehicle_ids):
        theta = (2.0 * math.pi * index) / float(len(vehicle_ids))
        x = float(center_x) + radius * math.cos(theta)
        y = float(center_y) + radius * math.sin(theta)
        yaw = math.atan2(float(center_y) - y, float(center_x) - x)
        episodes[vid] = [_position_step(x, y, altitude, yaw, hold_s)]
    return episodes


def build_forward_backward_waypoints(speed, leg_hold_s, cycles):
    cycles = max(1, int(cycles))
    signed_speed = abs(float(speed))
    if signed_speed <= 0.0:
        raise ValueError("Rover speed must be greater than zero.")

    waypoints = []
    for _ in range(cycles):
        waypoints.append({
            "mode": "rover_direct",
            "x": 0.0,
            "y": 0.0,
            "z": 0.0,
            "yaw": 0.0,
            "hold": float(leg_hold_s),
            "speed": signed_speed,
            "steering": 0.0,
        })
        waypoints.append({
            "mode": "rover_direct",
            "x": 0.0,
            "y": 0.0,
            "z": 0.0,
            "yaw": 0.0,
            "hold": float(leg_hold_s),
            "speed": -signed_speed,
            "steering": 0.0,
        })
    return waypoints
