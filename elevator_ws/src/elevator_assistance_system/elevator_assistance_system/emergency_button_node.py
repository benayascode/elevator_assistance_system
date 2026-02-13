#!/usr/bin/env python3
"""
Emergency Button Node - Provides interface to press the emergency button.
Can be triggered via ROS2 service call or topic.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


class EmergencyButtonNode(Node):
    """Provides interface to press the emergency button in the elevator."""

    def __init__(self) -> None:
        super().__init__("emergency_button_node")
        
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        
        # Publisher to send button press events
        self.button_pub = self.create_publisher(Bool, "/elevator/emergency_button", qos)
        
        # Service to allow pressing the button via service call
        self.button_service = self.create_service(
            Trigger, 
            "/elevator/press_emergency_button", 
            self.press_button_callback
        )
        
        self.get_logger().info("Emergency button node ready.")
        self.get_logger().info("Press button via: ros2 service call /elevator/press_emergency_button std_srvs/srv/Trigger")
        self.get_logger().info("Or publish to topic: ros2 topic pub /elevator/emergency_button std_msgs/msg/Bool '{data: true}'")

    def press_button_callback(self, request, response):
        """Service callback to press the emergency button."""
        msg = Bool()
        msg.data = True
        self.button_pub.publish(msg)
        self.get_logger().warn("Emergency button pressed via service call!")
        response.success = True
        response.message = "Emergency button pressed successfully"
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EmergencyButtonNode()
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
