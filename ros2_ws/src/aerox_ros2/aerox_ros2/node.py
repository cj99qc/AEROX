"""Minimal ROS 2 node that validates and republishes mission envelopes."""

from __future__ import annotations

from rclpy.node import Node
from std_msgs.msg import String

from .wire import decode_envelope, encode_envelope


class MissionContractBridge(Node):
    """Validate incoming JSON envelopes and publish canonical JSON envelopes."""

    def __init__(self) -> None:
        super().__init__("aerox_mission_contract_bridge")
        self.declare_parameter("input_topic", "/aerox/mission_contract")
        self.declare_parameter("output_topic", "/aerox/validated_mission_contract")
        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value
        self._publisher = self.create_publisher(String, output_topic, 10)
        self._subscription = self.create_subscription(
            String, input_topic, self._on_message, 10
        )

    def _on_message(self, message: String) -> None:
        try:
            envelope = decode_envelope(message.data)
        except (TypeError, ValueError) as exc:
            self.get_logger().warning(f"Rejected mission envelope: {exc}")
            return
        output = String()
        output.data = encode_envelope(envelope)
        self._publisher.publish(output)


def main(args: list[str] | None = None) -> None:
    import rclpy

    rclpy.init(args=args)
    node = MissionContractBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
