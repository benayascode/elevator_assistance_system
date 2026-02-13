#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String, Bool, Float64

class EmergencyHandler(Node):
    """Handles emergency alerts and opens the emergency cabinet."""

    def __init__(self) -> None:
        super().__init__("emergency_handler_node")

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(String, "/elevator/emergency_alert", self.on_alert, qos)
        self.create_subscription(Bool, "/elevator/stuck", self.on_stuck, qos)
        self.create_subscription(Bool, "/elevator/help_request", self.on_help, qos)

        self.cabinet_pub = self.create_publisher(Float64, "/elevator/cabinet_cmd", qos)
        self.reassurance_pub = self.create_publisher(String, "/elevator/reassurance", qos)

        self.get_logger().info("Emergency handler ready.")

    def on_alert(self, msg: String) -> None:
        self.get_logger().error(f"Emergency alert: {msg.data}")
        self.trigger_cabinet_open()
        self.send_reassurance("Emergency detected. Please remain calm, assistance is on the way.")

    def on_stuck(self, msg: Bool) -> None:
        if msg.data:
            self.get_logger().warn("Stuck signal received.")
            self.trigger_cabinet_open()
            self.send_reassurance("Elevator stuck. Supplies available. Await help.")

    def on_help(self, msg: Bool) -> None:
        if msg.data:
            self.get_logger().warn("Manual help request detected.")
            self.trigger_cabinet_open()
            self.send_reassurance("Help button pressed. Stay calm; help is notified.")

    def trigger_cabinet_open(self) -> None:
        msg = Float64()
        msg.data = 0.35  # This matches the <upper> limit in your SDF
        self.cabinet_pub.publish(msg)
        self.get_logger().info("Publishing command to slide cabinet door open.")

    def send_reassurance(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.reassurance_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EmergencyHandler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Check if it's already shut down to avoid the RCLError
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()


