#!/usr/bin/env python3
import json
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String, Bool


class ElevatorMonitor(Node):
    """Monitors elevator state and raises emergency if stuck."""

    def __init__(self) -> None:
        super().__init__("elevator_monitor_node")

        self.declare_parameter("stuck_timeout", 10.0)
        self.stuck_timeout = float(self.get_parameter("stuck_timeout").value)
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(String, "/elevator/state", self.on_state, qos)
        self.alert_pub = self.create_publisher(String, "/elevator/emergency_alert", qos)
        self.stuck_pub = self.create_publisher(Bool, "/elevator/stuck", qos)

        self.last_state_time: Optional[float] = None
        self.last_moving_time: Optional[float] = None
        self.current_floor: Optional[int] = None
        self.target_floor: Optional[int] = None
        self.emergency_active: bool = False


        self.create_timer(1.0, self.check_stuck)
        self.get_logger().info("Elevator monitor ready.")

    def on_state(self, msg: String) -> None:
        try:
            state = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn("Received malformed state message.")
            return
        now = self.get_clock().now().seconds_nanoseconds()[0]
        self.last_state_time = now
        self.current_floor = state.get("current_floor")
        self.target_floor = state.get("target_floor")
        self.emergency_active = bool(state.get("emergency", False))

        moving = bool(state.get("moving", False))

        if moving:
            self.last_moving_time = now


    def check_stuck(self) -> None:
        now = self.get_clock().now().seconds_nanoseconds()[0]

        if (
            self.last_state_time is None
            or self.last_moving_time is None
            or self.current_floor is None
            or self.target_floor is None
        ):
            return

        # During emergency mode the controller intentionally stops motion; don't flag as "stuck".
        if self.emergency_active:
            return

        # 🔑 KEY FIX: only check stuck if elevator SHOULD be moving
        if self.current_floor != self.target_floor:
            if (now - self.last_moving_time) >= self.stuck_timeout:
                alert = String()
                alert.data = "Elevator appears stuck between floors."
                self.alert_pub.publish(alert)

                stuck_msg = Bool()
                stuck_msg.data = True
                self.stuck_pub.publish(stuck_msg)

                self.last_moving_time = now  # prevent spamming
                self.get_logger().warn("Stuck condition detected.")



def main(args=None) -> None:
    rclpy.init(args=args)
    node = ElevatorMonitor() 
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Only shutdown if it hasn't been shut down yet
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == "__main__":
    main()


