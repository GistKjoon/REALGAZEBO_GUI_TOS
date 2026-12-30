#!/usr/bin/env python3
"""
Episode runner for custom episodes.

Supported step modes:
  - position: PX4 offboard position control (aerial / boat style)
  - rover_direct: direct Gazebo rover control

JSON schema:
{
  "position_frame": "world_xy_local_z",
  "vehicles": {
    "1": [
      {
        "mode": "position",
        "x": 0.0,
        "y": 0.0,
        "z": 3.0,
        "yaw": 0.0,
        "hold": 5.0,
        "speed": 0.0,
        "steering": 0.0
      }
    ]
  },
  "vehicle_registry": {
    "1": {
      "vehicle_type": "x500",
      "model_index": 0
    }
  }
}

Coordinate convention:
  - `position_frame = "world_xy_local_z"` means:
    - `x`, `y`: world/simulation XY coordinates (Gazebo ENU: x = east, y = north)
    - `z`: local +up relative altitude
  - The runner converts world XY to each vehicle's PX4 local frame using the
    spawn coordinates stored in `vehicle_registry`. PX4 local is NED
    (x = north, y = east), so the X and Y axes are swapped.

`z` is stored as +up in JSON and converted to PX4 NED (-z) for position steps.
"""
import argparse
import json
import math
import time
from dataclasses import dataclass
from typing import Dict, List

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleGlobalPosition,
    VehicleLocalPosition,
    VehicleStatus,
)

try:
    from gz.transport13 import Node as GzNode
    import gz.msgs10.actuators_pb2 as gz_actuators_pb2
    import gz.msgs10.double_pb2 as gz_double_pb2

    GZ_TRANSPORT_AVAILABLE = True
except ImportError:
    GzNode = None
    gz_actuators_pb2 = None
    gz_double_pb2 = None
    GZ_TRANSPORT_AVAILABLE = False


ROVER_SPEED_SCALE = 8.0

# Horizontal acceptance radius per vehicle type (meters).
ACCEPTANCE_RADIUS_M = {"x500": 1.0, "lc_62": 1.0, "boat": 2.0}
DEFAULT_ACCEPTANCE_RADIUS_M = 1.5
VERTICAL_TOLERANCE_M = 1.5


def _horizontal_arrived(dx: float, dy: float, radius: float) -> bool:
    """Pure arrival predicate: horizontal distance within acceptance radius."""
    return math.hypot(dx, dy) <= radius


@dataclass
class VehicleState:
    vehicle_id: int
    vehicle_type: str
    waypoints: List[dict]
    direct_control: bool
    spawn_x: float = 0.0
    spawn_y: float = 0.0
    spawn_z: float = 0.0

    ocm_pub: any = None
    ts_pub: any = None
    cmd_pub: any = None
    rover_motor_pub: any = None
    rover_steering_pub: any = None

    last_status: VehicleStatus = None
    last_local_pos: VehicleLocalPosition = None
    last_global_pos: VehicleGlobalPosition = None

    ready_since: float = None
    last_arm_cmd_time: float = 0.0
    last_offboard_cmd_time: float = 0.0
    last_takeoff_cmd_time: float = 0.0

    wp_idx: int = 0
    wp_start: float = 0.0
    arrived_at: float = None
    done: bool = False

    setpoint: TrajectorySetpoint = None
    takeoff_alt: float = 0.0
    takeoff_done: bool = False
    offboard_sent: bool = False
    rover_connections_logged: bool = False
    rover_stop_sent: bool = False


class EpisodeRunner(Node):
    def __init__(
        self,
        episode: dict,
        start_delay: float,
        auto_exit: bool,
        arrival_timeout: float = 60.0,
        legacy_hold: bool = False,
    ):
        super().__init__("episode_runner")
        self.start_time = time.monotonic()
        self.start_delay = float(start_delay)
        self.auto_exit = bool(auto_exit)
        self.arrival_timeout = float(arrival_timeout)
        self.legacy_hold = bool(legacy_hold)
        self.position_frame = str(episode.get("position_frame", "world_xy_local_z"))
        self.vehicles: Dict[int, VehicleState] = {}
        self.vehicle_registry = {
            int(vehicle_id): entry for vehicle_id, entry in episode.get("vehicle_registry", {}).items()
        }
        self.gz_node = GzNode() if GZ_TRANSPORT_AVAILABLE else None

        for vid_str, raw_steps in episode.get("vehicles", {}).items():
            vehicle_id = int(vid_str)
            if not raw_steps:
                continue

            vehicle_meta = self.vehicle_registry.get(vehicle_id, {})
            vehicle_type = str(vehicle_meta.get("vehicle_type", "unknown"))
            steps = [self._normalize_step(step) for step in raw_steps]
            direct_control = (
                vehicle_type == "rover_ackermann"
                or any(step.get("mode") == "rover_direct" for step in steps)
            )

            if direct_control:
                state = self._create_rover_state(vehicle_id, vehicle_type, vehicle_meta, steps)
            else:
                state = self._create_position_state(vehicle_id, vehicle_type, steps)

            self.vehicles[vehicle_id] = state

        self.create_timer(0.05, self.publish_setpoints)
        self.create_timer(0.1, self.state_machine)
        self.get_logger().info(
            f"Loaded {len(self.vehicles)} vehicles (position_frame={self.position_frame})"
        )

    def _normalize_step(self, step: dict) -> dict:
        mode = str(step.get("mode", "position"))
        return {
            "mode": mode,
            "x": float(step.get("x", 0.0)),
            "y": float(step.get("y", 0.0)),
            "z": float(step.get("z", 0.0)),
            "yaw": float(step.get("yaw", 0.0)),
            "hold": float(step.get("hold", 5.0)),
            "speed": float(step.get("speed", 0.0)),
            "steering": float(step.get("steering", 0.0)),
            "arrival_radius": (
                float(step["arrival_radius"]) if step.get("arrival_radius") is not None else None
            ),
        }

    def _resolve_position_step_xy_ned(self, spawn_x: float, spawn_y: float, step: dict):
        x = float(step.get("x", 0.0))
        y = float(step.get("y", 0.0))
        z = float(step.get("z", 0.0))
        if self.position_frame == "world_xy_local_z":
            # World is ENU (x=east, y=north), PX4 local is NED (x=north, y=east).
            local_x = y - spawn_y
            local_y = x - spawn_x
        else:
            local_x = x
            local_y = y
        return local_x, local_y, -z

    def _create_position_state(self, vehicle_id: int, vehicle_type: str, steps: List[dict]) -> VehicleState:
        ns_in_prefix = f'vehicle{vehicle_id}/fmu/in/'
        ns_out_prefix = f'vehicle{vehicle_id}/fmu/out/'
        vehicle_meta = self.vehicle_registry.get(vehicle_id, {})
        spawn_x = float(vehicle_meta.get("spawn_x", 0.0))
        spawn_y = float(vehicle_meta.get("spawn_y", 0.0))
        spawn_z = float(vehicle_meta.get("spawn_z", 0.0))

        ocm_pub = self.create_publisher(
            OffboardControlMode, f'{ns_in_prefix}offboard_control_mode', qos_profile_sensor_data
        )
        ts_pub = self.create_publisher(TrajectorySetpoint, f'{ns_in_prefix}trajectory_setpoint', 10)
        cmd_pub = self.create_publisher(VehicleCommand, f'{ns_in_prefix}vehicle_command', 10)

        first_step = steps[0]
        local_x, local_y, ned_z = self._resolve_position_step_xy_ned(
            spawn_x,
            spawn_y,
            first_step,
        )
        setpoint = TrajectorySetpoint()
        setpoint.position[0] = local_x
        setpoint.position[1] = local_y
        setpoint.position[2] = ned_z
        setpoint.yaw = float("nan")

        state = VehicleState(
            vehicle_id=vehicle_id,
            vehicle_type=vehicle_type,
            waypoints=steps,
            direct_control=False,
            spawn_x=spawn_x,
            spawn_y=spawn_y,
            spawn_z=spawn_z,
            ocm_pub=ocm_pub,
            ts_pub=ts_pub,
            cmd_pub=cmd_pub,
            setpoint=setpoint,
            takeoff_alt=abs(first_step["z"]),
            wp_start=self.start_time,
        )

        self.create_subscription(
            VehicleStatus,
            f'{ns_out_prefix}vehicle_status_v1',
            lambda msg, vid=vehicle_id: self.status_callback(vid, msg),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            VehicleLocalPosition,
            f'{ns_out_prefix}vehicle_local_position',
            lambda msg, vid=vehicle_id: self.local_pos_callback(vid, msg),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            VehicleGlobalPosition,
            f'{ns_out_prefix}vehicle_global_position',
            lambda msg, vid=vehicle_id: self.global_pos_callback(vid, msg),
            qos_profile_sensor_data,
        )
        return state

    def _create_rover_state(self, vehicle_id: int, vehicle_type: str, vehicle_meta: dict, steps: List[dict]) -> VehicleState:
        if not GZ_TRANSPORT_AVAILABLE or self.gz_node is None:
            raise RuntimeError(
                "gz transport Python bindings are not available; rover_direct steps cannot run."
            )

        model_index = int(vehicle_meta.get("model_index", vehicle_id - 1))
        motor_topic = f'/model/rover_ackermann_{model_index}/command/motor_speed'
        steering_topic = f'/model/rover_ackermann_{model_index}/servo_0'

        motor_pub = self.gz_node.advertise(motor_topic, gz_actuators_pb2.Actuators)
        steering_pub = self.gz_node.advertise(steering_topic, gz_double_pb2.Double)
        if not motor_pub.valid() or not steering_pub.valid():
            raise RuntimeError(
                f"Failed to advertise rover Gazebo topics for vehicle{vehicle_id}: "
                f"{motor_topic}, {steering_topic}"
            )

        self.get_logger().info(
            f"vehicle{vehicle_id}: rover direct control topics ready ({motor_topic}, {steering_topic})"
        )

        return VehicleState(
            vehicle_id=vehicle_id,
            vehicle_type=vehicle_type or "rover_ackermann",
            waypoints=steps,
            direct_control=True,
            spawn_x=float(vehicle_meta.get("spawn_x", 0.0)),
            spawn_y=float(vehicle_meta.get("spawn_y", 0.0)),
            spawn_z=float(vehicle_meta.get("spawn_z", 0.0)),
            rover_motor_pub=motor_pub,
            rover_steering_pub=steering_pub,
            wp_start=0.0,
        )

    def publish_setpoints(self):
        for state in self.vehicles.values():
            if state.direct_control:
                continue
            ocm = OffboardControlMode()
            ocm.position = True
            ocm.velocity = False
            ocm.acceleration = False
            ocm.attitude = False
            ocm.body_rate = False
            ocm.direct_actuator = False
            state.ocm_pub.publish(ocm)
            state.ts_pub.publish(state.setpoint)

    def send_command(self, state: VehicleState, command, p1=0.0, p2=0.0, p3=0.0, p4=0.0, p5=0.0, p6=0.0, p7=0.0):
        msg = VehicleCommand()
        msg.target_system = state.vehicle_id
        msg.target_component = 0
        msg.command = int(command)
        msg.param1 = float(p1)
        msg.param2 = float(p2)
        msg.param3 = float(p3)
        msg.param4 = float(p4)
        msg.param5 = float(p5)
        msg.param6 = float(p6)
        msg.param7 = float(p7)
        msg.from_external = True
        state.cmd_pub.publish(msg)

    def status_callback(self, vehicle_id: int, msg: VehicleStatus):
        if vehicle_id in self.vehicles:
            self.vehicles[vehicle_id].last_status = msg

    def local_pos_callback(self, vehicle_id: int, msg: VehicleLocalPosition):
        if vehicle_id in self.vehicles:
            self.vehicles[vehicle_id].last_local_pos = msg

    def global_pos_callback(self, vehicle_id: int, msg: VehicleGlobalPosition):
        if vehicle_id in self.vehicles:
            self.vehicles[vehicle_id].last_global_pos = msg

    def local_position_ready(self, state: VehicleState, now: float) -> bool:
        if state.last_local_pos is None:
            state.ready_since = None
            return False
        if not (state.last_local_pos.xy_valid and state.last_local_pos.z_valid):
            state.ready_since = None
            return False
        if state.ready_since is None:
            state.ready_since = now
            return False
        return (now - state.ready_since) >= 1.0

    def desired_yaw(self, state: VehicleState, yaw: float) -> float:
        if state.last_local_pos and state.last_local_pos.heading_good_for_control:
            return float(yaw)
        return float("nan")

    def state_machine(self):
        now = time.monotonic()
        elapsed = now - self.start_time

        all_done = True
        for state in self.vehicles.values():
            if state.direct_control:
                self._run_direct_control_vehicle(state, now, elapsed)
                all_done = all_done and state.done
                continue

            self._run_position_vehicle(state, now, elapsed)
            all_done = all_done and state.done

        if self.auto_exit and all_done:
            self.get_logger().info("Episode finished, exiting")
            rclpy.shutdown()

    def _run_position_vehicle(self, state: VehicleState, now: float, elapsed: float):
        if state.last_status is None:
            state.done = False
            return

        if state.last_status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            state.offboard_sent = False
            state.takeoff_done = False

        if state.last_status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            if not self.local_position_ready(state, now):
                state.done = False
                return
            if now - state.last_arm_cmd_time > 1.0:
                self.send_command(state, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                state.last_arm_cmd_time = now
            state.done = False
            return

        if not state.takeoff_done:
            if state.last_global_pos is None or state.last_local_pos is None:
                state.done = False
                return
            if now - state.last_takeoff_cmd_time > 1.0:
                self.send_command(
                    state,
                    VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF,
                    -1.0,
                    0.0,
                    0.0,
                    float(state.last_local_pos.heading),
                    float(state.last_global_pos.lat),
                    float(state.last_global_pos.lon),
                    float(state.last_global_pos.alt + state.takeoff_alt),
                )
                state.last_takeoff_cmd_time = now
            if state.last_status.takeoff_time > 0 or state.last_local_pos.z < -0.5:
                state.takeoff_done = True
            state.done = False
            return

        if state.last_status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            state.offboard_sent = False
            if now - state.last_offboard_cmd_time > 1.0 and elapsed > self.start_delay:
                self.send_command(state, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                state.last_offboard_cmd_time = now
            state.done = False
            return

        if not state.offboard_sent:
            state.offboard_sent = True
            state.wp_start = now
            state.arrived_at = None

        if state.wp_idx < len(state.waypoints):
            step = state.waypoints[state.wp_idx]
            local_x, local_y, ned_z = self._resolve_position_step_xy_ned(
                state.spawn_x,
                state.spawn_y,
                step,
            )
            state.setpoint.position[0] = local_x
            state.setpoint.position[1] = local_y
            state.setpoint.position[2] = ned_z
            state.setpoint.yaw = self.desired_yaw(state, step["yaw"])

            if self.legacy_hold:
                if now - state.wp_start > step["hold"]:
                    state.wp_idx += 1
                    state.wp_start = now
                    state.arrived_at = None
                state.done = False
                return

            radius = step.get("arrival_radius")
            if radius is None:
                radius = ACCEPTANCE_RADIUS_M.get(state.vehicle_type, DEFAULT_ACCEPTANCE_RADIUS_M)

            if state.arrived_at is None and state.last_local_pos is not None:
                dx = local_x - float(state.last_local_pos.x)
                dy = local_y - float(state.last_local_pos.y)
                dz = ned_z - float(state.last_local_pos.z)
                if _horizontal_arrived(dx, dy, radius) and abs(dz) <= VERTICAL_TOLERANCE_M:
                    state.arrived_at = now
                    self.get_logger().info(
                        f"vehicle{state.vehicle_id}: waypoint {state.wp_idx + 1}/"
                        f"{len(state.waypoints)} arrived (d={math.hypot(dx, dy):.2f} m)"
                    )

            if state.arrived_at is not None:
                if now - state.arrived_at > step["hold"]:
                    state.wp_idx += 1
                    state.wp_start = now
                    state.arrived_at = None
            elif self.arrival_timeout > 0.0 and now - state.wp_start > self.arrival_timeout:
                self.get_logger().warning(
                    f"vehicle{state.vehicle_id}: waypoint {state.wp_idx + 1}/"
                    f"{len(state.waypoints)} not reached within "
                    f"{self.arrival_timeout:.1f} s, advancing anyway"
                )
                state.wp_idx += 1
                state.wp_start = now
                state.arrived_at = None
            state.done = False
        else:
            state.done = True

    def _run_direct_control_vehicle(self, state: VehicleState, now: float, elapsed: float):
        if elapsed < self.start_delay:
            state.done = False
            return

        if state.wp_idx >= len(state.waypoints):
            if not state.rover_stop_sent:
                self._publish_rover_command(state, 0.0, 0.0)
                state.rover_stop_sent = True
            state.done = True
            return

        if state.wp_start == 0.0:
            state.wp_start = now

        step = state.waypoints[state.wp_idx]
        if step.get("mode") != "rover_direct":
            self.get_logger().error(
                f"vehicle{state.vehicle_id}: step {state.wp_idx + 1} is not rover_direct."
            )
            if not state.rover_stop_sent:
                self._publish_rover_command(state, 0.0, 0.0)
                state.rover_stop_sent = True
            state.done = True
            return

        if not state.rover_connections_logged:
            if state.rover_motor_pub.has_connections() and state.rover_steering_pub.has_connections():
                self.get_logger().info(f"vehicle{state.vehicle_id}: rover transport links connected.")
                state.rover_connections_logged = True

        self._publish_rover_command(
            state,
            float(step.get("speed", 0.0)),
            float(step.get("steering", 0.0)),
        )
        state.rover_stop_sent = False

        if now - state.wp_start > float(step.get("hold", 0.0)):
            state.wp_idx += 1
            state.wp_start = now

        state.done = False

    def _publish_rover_command(self, state: VehicleState, speed: float, steering: float):
        motor_msg = gz_actuators_pb2.Actuators()
        motor_msg.velocity.append(float(speed) * ROVER_SPEED_SCALE)

        steering_msg = gz_double_pb2.Double()
        steering_msg.data = float(steering)

        state.rover_motor_pub.publish(motor_msg)
        state.rover_steering_pub.publish(steering_msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--episode", required=True, help="Episode JSON path")
    parser.add_argument("--start-delay", type=float, default=0.5)
    parser.add_argument("--auto-exit", action="store_true")
    parser.add_argument(
        "--arrival-timeout",
        type=float,
        default=60.0,
        help="Seconds to wait for waypoint arrival before advancing anyway (0 disables)",
    )
    parser.add_argument(
        "--legacy-hold",
        action="store_true",
        help="Use legacy time-only waypoint advancing (no arrival detection)",
    )
    args = parser.parse_args()

    with open(args.episode, "r", encoding="utf-8") as f:
        episode = json.load(f)

    rclpy.init()
    node = EpisodeRunner(
        episode,
        args.start_delay,
        args.auto_exit,
        arrival_timeout=args.arrival_timeout,
        legacy_hold=args.legacy_hold,
    )
    rclpy.spin(node)


if __name__ == "__main__":
    main()
