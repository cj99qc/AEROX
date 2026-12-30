"""Read-only PX4 SITL observer. Writes bounded JSONL status and local pose."""
from __future__ import annotations

import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus


class Px4Observer(Node):
    def __init__(self, output: str) -> None:
        super().__init__("aerox_px4_observer")
        self._out = Path(output).expanduser()
        self._out.parent.mkdir(parents=True, exist_ok=True)
        self._stream = self._out.open("w", encoding="utf-8")
        self._count = 0
        self._started = time.monotonic()
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v1",
                                 self._status, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position",
                                 self._position, qos_profile_sensor_data)
        self.create_timer(1.0, self._timeout)

    def _write(self, kind: str, message) -> None:
        self._count += 1
        row = {"kind": kind, "received_monotonic_s": time.monotonic(),
               "sequence": self._count}
        if kind == "status":
            row.update(system_id=int(message.system_id), nav_state=int(message.nav_state),
                       arming_state=int(message.arming_state), failsafe=bool(message.failsafe),
                       pre_flight_checks_pass=bool(message.pre_flight_checks_pass))
        else:
            row.update(timestamp_sample_us=int(message.timestamp_sample),
                       x_ned_m=float(message.x), y_ned_m=float(message.y), z_ned_m=float(message.z),
                       vx_ned_m_s=float(message.vx), vy_ned_m_s=float(message.vy), vz_ned_m_s=float(message.vz),
                       xy_valid=bool(message.xy_valid), z_valid=bool(message.z_valid))
        self._stream.write(json.dumps(row, allow_nan=False) + "\n")
        self._stream.flush()
        self.get_logger().info(f"received PX4 {kind} sample #{self._count}")

    def _status(self, message: VehicleStatus) -> None:
        self._write("status", message)

    def _position(self, message: VehicleLocalPosition) -> None:
        self._write("local_position_ned", message)

    def _timeout(self) -> None:
        if self._count == 0 and time.monotonic() - self._started > 30:
            self.get_logger().error("No PX4 samples after 30 seconds. Check agent, namespace, build and DDS QoS.")
            raise SystemExit(2)

    def close(self) -> None:
        self._stream.close()


def main(args=None) -> None:
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default="artifacts/px4-single/telemetry.jsonl")
    options, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = Px4Observer(options.output)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
