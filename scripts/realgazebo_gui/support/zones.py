#!/usr/bin/env python3
"""Zone (geofence) model and pure geometry helpers.

A zone dict has:
  zone_id: int
  kind:    "keep_out" | "keep_in"
  shape:   "polygon" | "circle"
  points:  [[x, y], ...]            (polygon)
  center:  [x, y], radius: float    (circle)
  name:    str                       (optional display name)
  min_alt / max_alt: float | None    (altitude band, +up meters; None = unbounded)
  enabled: bool                      (disabled zones render faint and are ignored)
"""

import math

ZONE_KINDS = ("keep_out", "keep_in")
ZONE_SHAPES = ("polygon", "circle")


def normalize_zone(zone, fallback_id=0):
    """Coerce any historical or hand-written zone dict into the v2 schema.

    Returns None when the geometry is unusable.
    """
    if not isinstance(zone, dict):
        return None
    shape = str(zone.get("shape", "polygon"))
    if shape not in ZONE_SHAPES:
        shape = "polygon"
    normalized = {
        "zone_id": int(zone.get("zone_id", fallback_id) or fallback_id),
        "kind": "keep_in" if str(zone.get("kind")) == "keep_in" else "keep_out",
        "shape": shape,
        "name": str(zone.get("name", "") or ""),
        "enabled": bool(zone.get("enabled", True)),
        "min_alt": None if zone.get("min_alt") is None else float(zone["min_alt"]),
        "max_alt": None if zone.get("max_alt") is None else float(zone["max_alt"]),
    }
    if shape == "circle":
        center = zone.get("center") or []
        try:
            normalized["center"] = [float(center[0]), float(center[1])]
            normalized["radius"] = float(zone.get("radius", 0.0))
        except Exception:
            return None
        if normalized["radius"] <= 0.0:
            return None
        normalized["points"] = []
    else:
        try:
            points = [[float(x), float(y)] for x, y in (zone.get("points") or [])]
        except Exception:
            return None
        if len(points) < 3:
            return None
        normalized["points"] = points
        normalized["center"] = None
        normalized["radius"] = 0.0
    return normalized


def zone_label(zone, kind_labels=None):
    kind_labels = kind_labels or {"keep_out": "금지구역", "keep_in": "운용구역"}
    base = str(zone.get("name") or "").strip()
    if not base:
        base = f"{kind_labels.get(str(zone.get('kind')), '존')} Z{zone.get('zone_id', '')}"
    lo, hi = zone.get("min_alt"), zone.get("max_alt")
    if lo is not None or hi is not None:
        lo_text = "0" if lo is None else f"{float(lo):g}"
        hi_text = "∞" if hi is None else f"{float(hi):g}"
        base += f" {lo_text}~{hi_text}m"
    if not zone.get("enabled", True):
        base += " (꺼짐)"
    return base


def point_in_polygon(x, y, points):
    inside = False
    count = len(points)
    if count < 3:
        return False
    j = count - 1
    for i in range(count):
        xi, yi = float(points[i][0]), float(points[i][1])
        xj, yj = float(points[j][0]), float(points[j][1])
        if (yi > y) != (yj > y):
            cross_x = (xj - xi) * (y - yi) / (yj - yi) + xi
            if x < cross_x:
                inside = not inside
        j = i
    return inside


def _altitude_overlaps(zone, z):
    if z is None:
        return True
    lo = zone.get("min_alt")
    hi = zone.get("max_alt")
    if lo is not None and float(z) < float(lo):
        return False
    if hi is not None and float(z) > float(hi):
        return False
    return True


def zone_altitude_overlaps(zone, z):
    """Public wrapper: does altitude z fall inside the zone's altitude band?"""
    return _altitude_overlaps(zone, z)


def zone_contains(zone, x, y, z=None):
    """Horizontal containment, gated by the zone's altitude band when z given."""
    if not _altitude_overlaps(zone, z):
        return False
    if str(zone.get("shape", "polygon")) == "circle":
        center = zone.get("center") or [0.0, 0.0]
        return math.hypot(float(x) - float(center[0]), float(y) - float(center[1])) <= float(
            zone.get("radius", 0.0)
        )
    return point_in_polygon(float(x), float(y), zone.get("points") or [])


def _point_segment_distance(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    length_sq = dx * dx + dy * dy
    if length_sq <= 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / length_sq))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def zone_boundary_distance_xy(zone, x, y):
    """Horizontal distance from (x, y) to the zone boundary. 0.0 when inside."""
    x, y = float(x), float(y)
    if str(zone.get("shape", "polygon")) == "circle":
        center = zone.get("center") or [0.0, 0.0]
        d = math.hypot(x - float(center[0]), y - float(center[1])) - float(zone.get("radius", 0.0))
        return max(0.0, d)
    points = zone.get("points") or []
    if len(points) < 3:
        return float("inf")
    if point_in_polygon(x, y, points):
        return 0.0
    best = float("inf")
    j = len(points) - 1
    for i in range(len(points)):
        best = min(
            best,
            _point_segment_distance(
                x, y,
                float(points[j][0]), float(points[j][1]),
                float(points[i][0]), float(points[i][1]),
            ),
        )
        j = i
    return best


def _segments_intersect(ax, ay, bx, by, cx, cy, dx, dy):
    def orient(ox, oy, px, py, qx, qy):
        value = (px - ox) * (qy - oy) - (py - oy) * (qx - ox)
        if abs(value) < 1e-12:
            return 0
        return 1 if value > 0 else -1

    o1 = orient(ax, ay, bx, by, cx, cy)
    o2 = orient(ax, ay, bx, by, dx, dy)
    o3 = orient(cx, cy, dx, dy, ax, ay)
    o4 = orient(cx, cy, dx, dy, bx, by)
    if o1 != o2 and o3 != o4:
        return True

    def on_segment(ox, oy, px, py, qx, qy):
        return (
            min(ox, px) - 1e-12 <= qx <= max(ox, px) + 1e-12
            and min(oy, py) - 1e-12 <= qy <= max(oy, py) + 1e-12
        )

    if o1 == 0 and on_segment(ax, ay, bx, by, cx, cy):
        return True
    if o2 == 0 and on_segment(ax, ay, bx, by, dx, dy):
        return True
    if o3 == 0 and on_segment(cx, cy, dx, dy, ax, ay):
        return True
    if o4 == 0 and on_segment(cx, cy, dx, dy, bx, by):
        return True
    return False


def segment_intersects_zone(zone, x1, y1, x2, y2):
    """Horizontal test: does the segment touch the zone region?"""
    x1, y1, x2, y2 = float(x1), float(y1), float(x2), float(y2)
    if str(zone.get("shape", "polygon")) == "circle":
        center = zone.get("center") or [0.0, 0.0]
        return _point_segment_distance(
            float(center[0]), float(center[1]), x1, y1, x2, y2
        ) <= float(zone.get("radius", 0.0))
    points = zone.get("points") or []
    if len(points) < 3:
        return False
    if point_in_polygon(x1, y1, points) or point_in_polygon(x2, y2, points):
        return True
    j = len(points) - 1
    for i in range(len(points)):
        if _segments_intersect(
            x1, y1, x2, y2,
            float(points[j][0]), float(points[j][1]),
            float(points[i][0]), float(points[i][1]),
        ):
            return True
        j = i
    return False


def zone_blocks_task(zones, x, y, z=None):
    """True when (x, y, z) violates the enabled zones (inside a keep-out, or
    outside every keep-in when at least one keep-in exists)."""
    enabled = [zone for zone in zones or [] if zone.get("enabled", True)]
    for zone in enabled:
        if str(zone.get("kind")) == "keep_out" and zone_contains(zone, x, y, z):
            return True
    keep_ins = [zone for zone in enabled if str(zone.get("kind")) == "keep_in"]
    if keep_ins and not any(zone_contains(zone, x, y, z) for zone in keep_ins):
        return True
    return False
