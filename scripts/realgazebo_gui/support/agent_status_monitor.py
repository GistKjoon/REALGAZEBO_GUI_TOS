#!/usr/bin/env python3
"""ROS2 status monitor used by the RealGazebo GUI.

The script prints JSON lines to stdout so the PyQt launcher can consume status
updates without importing ROS2 modules in the GUI process.
"""

import argparse
import json
import time


def build_parser():
    parser = argparse.ArgumentParser()
    parser.add_argument("--vehicles", required=True, help="Comma separated vehicle ids, e.g. 1,2,3")
    parser.add_argument("--interval", type=float, default=0.5)
    parser.add_argument("--stale-after", type=float, default=3.0)
    parser.add_argument("--lost-after", type=float, default=10.0)
    return parser


def link_state_for_age(age, stale_after, lost_after):
    """Classify link freshness from the freshest telemetry age (None = never seen)."""
    if age is None:
        return "lost"
    if age <= float(stale_after):
        return "ok"
    if age <= float(lost_after):
        return "stale"
    return "lost"


def emit(payload):
    print(json.dumps(payload, separators=(",", ":")), flush=True)


def main():
    args = build_parser().parse_args()
    vehicle_ids = [int(value) for value in args.vehicles.split(",") if value.strip()]
    if not vehicle_ids:
        raise SystemExit("No vehicles to monitor.")

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from px4_msgs.msg import BatteryStatus, VehicleLocalPosition, VehicleStatus
    except Exception as exc:
        emit({"type": "error", "message": f"ROS2/PX4 imports failed: {exc}"})
        return 2

    class AgentStatusNode(Node):
        def __init__(self):
            super().__init__("realgazebo_gui_agent_status")
            self.snapshots = {
                vehicle_id: {
                    "vehicle_id": vehicle_id,
                    "battery_remaining": None,
                    "voltage_v": None,
                    "nav_state": None,
                    "arming_state": None,
                    "local_x": None,
                    "local_y": None,
                    "local_z": None,
                    "vx": None,
                    "vy": None,
                    "vz": None,
                    "last_battery": 0.0,
                    "last_status": 0.0,
                    "last_position": 0.0,
                }
                for vehicle_id in vehicle_ids
            }
            for vehicle_id in vehicle_ids:
                prefix = f"/vehicle{vehicle_id}/fmu/out"
                self.create_subscription(
                    BatteryStatus,
                    f"{prefix}/battery_status",
                    lambda msg, vid=vehicle_id: self.on_battery(vid, msg),
                    qos_profile_sensor_data,
                )
                self.create_subscription(
                    VehicleStatus,
                    f"{prefix}/vehicle_status_v1",
                    lambda msg, vid=vehicle_id: self.on_status(vid, msg),
                    qos_profile_sensor_data,
                )
                self.create_subscription(
                    VehicleLocalPosition,
                    f"{prefix}/vehicle_local_position",
                    lambda msg, vid=vehicle_id: self.on_position(vid, msg),
                    qos_profile_sensor_data,
                )
            self.create_timer(max(float(args.interval), 0.1), self.publish_snapshot)

        def on_battery(self, vehicle_id, msg):
            item = self.snapshots[vehicle_id]
            remaining = _safe_float(getattr(msg, "remaining", None))
            if remaining is not None and remaining < 0.0:
                # PX4 reports -1 when the battery estimate is unavailable.
                remaining = None
            item["battery_remaining"] = remaining
            item["voltage_v"] = _safe_float(getattr(msg, "voltage_v", None))
            item["last_battery"] = time.time()

        def on_status(self, vehicle_id, msg):
            item = self.snapshots[vehicle_id]
            item["nav_state"] = _safe_int(getattr(msg, "nav_state", None))
            item["arming_state"] = _safe_int(getattr(msg, "arming_state", None))
            item["last_status"] = time.time()

        def on_position(self, vehicle_id, msg):
            item = self.snapshots[vehicle_id]
            item["local_x"] = _safe_float(getattr(msg, "x", None))
            item["local_y"] = _safe_float(getattr(msg, "y", None))
            item["local_z"] = _safe_float(getattr(msg, "z", None))
            item["vx"] = _safe_float(getattr(msg, "vx", None))
            item["vy"] = _safe_float(getattr(msg, "vy", None))
            item["vz"] = _safe_float(getattr(msg, "vz", None))
            item["last_position"] = time.time()

        def publish_snapshot(self):
            now = time.time()
            vehicles = {}
            for vehicle_id, item in self.snapshots.items():
                out = dict(item)
                out["battery_age_s"] = _age(now, item["last_battery"])
                out["status_age_s"] = _age(now, item["last_status"])
                out["position_age_s"] = _age(now, item["last_position"])
                ages = (out["battery_age_s"], out["status_age_s"], out["position_age_s"])
                out["stale"] = all(
                    age is None or age > float(args.stale_after)
                    for age in ages
                )
                seen_ages = [age for age in ages if age is not None]
                out["link_age_s"] = min(seen_ages) if seen_ages else None
                out["link_state"] = link_state_for_age(
                    out["link_age_s"], args.stale_after, args.lost_after
                )
                vehicles[str(vehicle_id)] = out
            emit({"type": "snapshot", "time": now, "vehicles": vehicles})

    def _spin():
        rclpy.init()
        node = AgentStatusNode()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    _spin()
    return 0


def _safe_float(value):
    try:
        if value is None:
            return None
        return float(value)
    except Exception:
        return None


def _safe_int(value):
    try:
        if value is None:
            return None
        return int(value)
    except Exception:
        return None


def _age(now, timestamp):
    if not timestamp:
        return None
    return max(0.0, float(now) - float(timestamp))


if __name__ == "__main__":
    raise SystemExit(main())

