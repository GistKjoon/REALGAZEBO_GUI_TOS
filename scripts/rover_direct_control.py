#!/usr/bin/env python3
"""
Direct rover control for rover_ackermann models in Gazebo.

This bypasses ROS /cmd_vel and publishes directly to the Gazebo topics that the
rover model actually consumes:
  - /model/rover_ackermann_<index>/command/motor_speed
  - /model/rover_ackermann_<index>/servo_0

`vehicle-id` is the PX4 / ROS vehicle number. The corresponding Gazebo rover
model index is `vehicle-id - 1`, which matches the entity naming used by
`realgazebo.launch.py`.
"""
import argparse
import sys
import time

from gz.transport13 import Node as GzNode
import gz.msgs10.actuators_pb2 as gz_actuators_pb2
import gz.msgs10.double_pb2 as gz_double_pb2


DEFAULT_RATE_HZ = 10.0
DEFAULT_SPEED_SCALE = 8.0


def publish_rover_command(vehicle_id: int, speed: float, steering: float, duration: float):
    if vehicle_id <= 0:
        raise ValueError("vehicle-id must be >= 1")

    model_index = vehicle_id - 1
    motor_topic = f"/model/rover_ackermann_{model_index}/command/motor_speed"
    steering_topic = f"/model/rover_ackermann_{model_index}/servo_0"

    node = GzNode()
    motor_pub = node.advertise(motor_topic, gz_actuators_pb2.Actuators)
    steering_pub = node.advertise(steering_topic, gz_double_pb2.Double)

    if not motor_pub.valid() or not steering_pub.valid():
        raise RuntimeError(
            f"failed to advertise rover Gazebo topics: {motor_topic}, {steering_topic}"
        )

    motor_msg = gz_actuators_pb2.Actuators()
    motor_msg.velocity.append(float(speed) * DEFAULT_SPEED_SCALE)

    steering_msg = gz_double_pb2.Double()
    steering_msg.data = float(steering)

    # Give transport discovery a moment before first publish.
    time.sleep(0.2)

    if duration <= 0.0:
        for _ in range(3):
            motor_pub.publish(motor_msg)
            steering_pub.publish(steering_msg)
            time.sleep(0.05)
        return

    period = 1.0 / DEFAULT_RATE_HZ
    end_time = time.monotonic() + float(duration)
    while time.monotonic() < end_time:
        motor_pub.publish(motor_msg)
        steering_pub.publish(steering_msg)
        time.sleep(period)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--vehicle-id", type=int, required=True, help="Target rover vehicle id (vehicle#).")
    parser.add_argument("--speed", type=float, required=True, help="Signed rover speed command.")
    parser.add_argument("--duration", type=float, default=2.0, help="Seconds to keep publishing.")
    parser.add_argument("--steering", type=float, default=0.0, help="Steering angle command in radians.")
    args = parser.parse_args()

    publish_rover_command(
        vehicle_id=args.vehicle_id,
        speed=args.speed,
        steering=args.steering,
        duration=args.duration,
    )
    print(
        f"Published rover direct control: vehicle{args.vehicle_id}, "
        f"speed={args.speed}, steering={args.steering}, duration={args.duration}"
    )


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise
