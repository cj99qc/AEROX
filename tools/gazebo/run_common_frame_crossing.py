#!/usr/bin/env python3
"""Run a two-Iris PX4 Offboard crossing and record common-world separation."""

from __future__ import annotations

import csv
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from gazebo_msgs.msg import ModelStates
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition
from rclpy.node import Node

ROOT = Path(__file__).resolve().parents[2]
FRAME = "gazebo_world_enu"


class CrossingRun(Node):
    def __init__(self, output: Path) -> None:
        super().__init__("aerox_common_frame_crossing")
        self.models = {}
        self.model_receipt = {}
        self.local = {"px4_1": None, "px4_2": None}
        self.local_receipt = {}
        self.homes = {}
        self.last_command = {}
        self.started = time.monotonic()
        self.last_pose = {}
        self.csv_file = output.open("w", newline="")
        self.csv = csv.DictWriter(self.csv_file, fieldnames=[
            "elapsed_s", "drone_id", "world_east_m", "world_north_m", "world_up_m",
            "world_vx_m_s", "world_vy_m_s", "world_vz_m_s", "px4_local_x_n_m",
            "px4_local_y_e_m", "px4_local_z_d_m", "action", "give_way_drone",
            "predicted_min_distance_m",
        ])
        self.csv.writeheader()
        self.create_subscription(ModelStates, "/gazebo/model_states", self.model_cb, 20)
        self.pubs = {}
        for name in self.local:
            ns = f"/{name}/fmu"
            self.create_subscription(VehicleLocalPosition, ns + "/out/vehicle_local_position",
                                     lambda msg, key=name: self.local_cb(key, msg), 10)
            self.pubs[name] = (
                self.create_publisher(OffboardControlMode, ns + "/in/offboard_control_mode", 10),
                self.create_publisher(TrajectorySetpoint, ns + "/in/trajectory_setpoint", 10),
                self.create_publisher(VehicleCommand, ns + "/in/vehicle_command", 10),
            )
        self.timer = self.create_timer(0.05, self.tick)

    def model_cb(self, msg: ModelStates) -> None:
        for name in self.local:
            model = f"iris_{1 if name == 'px4_1' else 2}"
            if model not in msg.name:
                continue
            index = msg.name.index(model)
            pose, twist = msg.pose[index], msg.twist[index]
            self.models[name] = (pose.position.x, pose.position.y, pose.position.z,
                                 twist.linear.x, twist.linear.y, twist.linear.z)
            self.model_receipt[name] = time.monotonic() - self.started

    def local_cb(self, name: str, msg: VehicleLocalPosition) -> None:
        if msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid:
            self.local[name] = msg
            self.local_receipt[name] = time.monotonic()
            self.homes.setdefault(name, (msg.x, msg.y, msg.z))

    def command(self, name: str, command: int, p1: float, p2: float = 0.0) -> None:
        message = VehicleCommand()
        message.timestamp = self.get_clock().now().nanoseconds // 1000
        message.command = command
        message.param1, message.param2 = p1, p2
        message.target_system = 2 if name == "px4_1" else 3
        message.target_component = 1
        message.source_system = 1
        message.source_component = 1
        message.from_external = True
        self.pubs[name][2].publish(message)

    def tick(self) -> None:
        elapsed = time.monotonic() - self.started
        if len(self.models) != 2 or len(self.homes) != 2:
            return
        from aerox_core.fleet import DroneTrack, coordinate_separation

        tracks = []
        velocities = {}
        for name, pose in self.models.items():
            velocity = pose[3:6]
            velocities[name] = velocity
            tracks.append(DroneTrack(name, pose[0:3], velocity,
                                     self.model_receipt[name], FRAME))
        stale_local = any(time.monotonic() - self.local_receipt.get(name, 0.0) > 0.5
                          for name in self.local)
        result = coordinate_separation(tracks, now_s=elapsed,
                                       minimum_separation_m=5.0, max_track_age_s=0.5,
                                       lookahead_s=8.0)
        for name in self.local:
            mode_pub, setpoint_pub, _ = self.pubs[name]
            mode = OffboardControlMode()
            mode.timestamp = self.get_clock().now().nanoseconds // 1000
            mode.position = True
            mode_pub.publish(mode)
            local = self.local[name]
            home = self.homes[name]
            # PX4 local NED routes map to perpendicular Gazebo world axes.
            target = ((home[0], home[1] + 10.0, -3.0) if name == "px4_1"
                      else (home[0] + 10.0, home[1], -3.0))
            action = "CONSERVATIVE_HOLD" if stale_local else result.actions[name]
            desired = (local.x, local.y, local.z) if action != "CLEAR" else target
            sp = TrajectorySetpoint()
            sp.timestamp = self.get_clock().now().nanoseconds // 1000
            sp.position = list(desired)
            sp.velocity = [math.nan, math.nan, math.nan]
            sp.acceleration = [math.nan, math.nan, math.nan]
            sp.jerk = [math.nan, math.nan, math.nan]
            sp.yaw = 0.0
            sp.yawspeed = math.nan
            setpoint_pub.publish(sp)
            last_cmd = self.last_command.get(name, -math.inf)
            if 2.0 <= elapsed < 12.0 and elapsed - last_cmd >= 1.0:
                self.command(name, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.command(name, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.last_command[name] = elapsed
            pair = result.pair_assessments[0] if result.pair_assessments else None
            self.csv.writerow({
                "elapsed_s": f"{elapsed:.3f}", "drone_id": name,
                "world_east_m": f"{pose[0]:.4f}", "world_north_m": f"{pose[1]:.4f}",
                "world_up_m": f"{pose[2]:.4f}", "world_vx_m_s": f"{velocities[name][0]:.4f}",
                "world_vy_m_s": f"{velocities[name][1]:.4f}",
                "world_vz_m_s": f"{velocities[name][2]:.4f}",
                "px4_local_x_n_m": f"{local.x:.4f}", "px4_local_y_e_m": f"{local.y:.4f}",
                "px4_local_z_d_m": f"{local.z:.4f}", "action": action,
                "give_way_drone": (pair.give_way_drone if pair and
                                   pair.action == "YIELD_HOLD" else ""),
                "predicted_min_distance_m": (f"{pair.predicted_min_distance_m:.4f}"
                    if pair and pair.predicted_min_distance_m is not None else ""),
            })
        self.csv_file.flush()
        if elapsed > 35.0:
            self.get_logger().info("crossing capture complete")
            rclpy.shutdown()


def main() -> int:
    output = Path(sys.argv[1] if len(sys.argv) > 1 else
                  ROOT / "docs/evidence/gazebo_common_frame_crossing.csv")
    output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = CrossingRun(output)
    try:
        rclpy.spin(node)
    finally:
        node.csv_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
