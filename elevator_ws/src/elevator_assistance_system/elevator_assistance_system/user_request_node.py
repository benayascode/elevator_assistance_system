#!/usr/bin/env python3
import itertools

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Int32, Bool


class UserRequestNode(Node):
    """Simulates passenger button presses and handles emergency button clicks."""

    def __init__(self) -> None:
        super().__init__("user_request_node")
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.floor_pub = self.create_publisher(Int32, "/elevator/floor_request", qos)
        self.help_pub = self.create_publisher(Bool, "/elevator/help_request", qos)

        self.declare_parameter("floors", 7)
        self.declare_parameter("request_period", 12.0)
        self.declare_parameter("panic_after_requests", 0)  # Default to 0 (disabled)

        self.floors = int(self.get_parameter("floors").value)
        self.request_period = float(self.get_parameter("request_period").value)
        self.panic_after = int(self.get_parameter("panic_after_requests").value)

        self.request_iter = itertools.cycle(range(1, self.floors + 1))
        self.request_count = 0

        # Subscribe to emergency button clicks from the elevator
        self.create_subscription(
            Bool, 
            "/elevator/emergency_button", 
            self.on_emergency_button, 
            qos
        )

        self.create_timer(self.request_period, self.send_floor_request)
        self.get_logger().info("User request simulator ready.")
        if self.panic_after > 0:
            self.get_logger().info(f"Automatic panic simulation enabled (after {self.panic_after} requests).")
        else:
            self.get_logger().info("Emergency button mode: waiting for button press on /elevator/emergency_button")

    def on_emergency_button(self, msg: Bool) -> None:
        """Handle emergency button press from the elevator."""
        if msg.data:
            panic = Bool()
            panic.data = True
            self.help_pub.publish(panic)
            self.get_logger().warn("Emergency button pressed! Help request sent.")

    def send_floor_request(self) -> None:
        floor = next(self.request_iter)
        msg = Int32()
        msg.data = floor
        self.floor_pub.publish(msg)
        self.request_count += 1
        self.get_logger().info(f"Requesting floor {floor}")

        # If panic_after_requests > 0, enable automatic panic simulation (for testing).
        # Otherwise, rely on emergency button presses.
        if self.panic_after > 0 and self.request_count == self.panic_after:
            panic = Bool()
            panic.data = True
            self.help_pub.publish(panic)
            self.get_logger().warn("Simulating panic/help request (automatic mode).")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = UserRequestNode()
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


