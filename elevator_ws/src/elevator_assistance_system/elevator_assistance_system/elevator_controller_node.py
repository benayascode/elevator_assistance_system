#!/usr/bin/env python3
import json
import math
from typing import Optional

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from gazebo_msgs.srv import SetEntityState
from builtin_interfaces.msg import Duration as DurationMsg

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Int32, Bool, String
from gazebo_msgs.msg import EntityState
from std_srvs.srv import Trigger

import time


class ElevatorController(Node):
    """Controls elevator movement, doors, and emergency cabinet."""

    def __init__(self) -> None:
        super().__init__("elevator_controller_node")
        # NOTE: This topic only affects Gazebo if a JointTrajectoryController is actually running.
        # In this project the Gazebo GUI is kept in sync via /gazebo/set_entity_state.
        self.joint_command_pub = self.create_publisher(
            JointTrajectory,
            "/elevator/joint_trajectory_controller/command",
            10,
        )
        # Parameters with safe defaults
        self.declare_parameter("floors", 7)
        self.declare_parameter("height_per_floor", 3.0)
        self.declare_parameter("cabin_speed", 1.0)
        self.declare_parameter("door_open_time", 4.0)
        self.declare_parameter("state_publish_rate", 5.0)
        # Door motion (prismatic slide). These should match the SDF joint axis/limits.
        # With two split doors, this is the per-panel travel amount.
        # Default 0.4m = "half-open" (total opening is 0.8m).
        self.declare_parameter("door_open_distance", 0.4)  # meters
        self.declare_parameter("door_speed", 0.6)  # m/s
        # Throttle /gazebo/set_entity_state calls to avoid jitter from request backlogs.
        self.declare_parameter("visual_update_rate", 25.0)  # Hz
        # If true, update Gazebo visuals by calling /gazebo/set_entity_state.
        # This makes the Gazebo GUI reflect motion even without ros2_control controllers.
        self.declare_parameter("visual_control_via_entity_state", True)
        # Offset between "floor height" (0 at floor 1) and the spawned model's Z in Gazebo.
        # Matches the <model><pose> Z in model.sdf (0.5) by default.
        self.declare_parameter("model_pose_z_offset", 0.5)

        self.floors = int(self.get_parameter("floors").value)
        self.height_per_floor = float(self.get_parameter("height_per_floor").value)
        self.speed = float(self.get_parameter("cabin_speed").value)
        self.door_open_time = float(self.get_parameter("door_open_time").value)
        state_rate = float(self.get_parameter("state_publish_rate").value)
        self.door_open_distance = float(self.get_parameter("door_open_distance").value)
        self.door_speed = float(self.get_parameter("door_speed").value)
        self.visual_update_rate = float(self.get_parameter("visual_update_rate").value)
        self.visual_control_via_entity_state = bool(
            self.get_parameter("visual_control_via_entity_state").value
        )
        self.model_pose_z_offset = float(self.get_parameter("model_pose_z_offset").value)

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.state_pub = self.create_publisher(String, "/elevator/state", qos)
        self.create_subscription(Int32, "/elevator/floor_request", self.on_floor_request, qos)
        self.create_subscription(Bool, "/elevator/help_request", self.on_help_request, qos)
        self.create_subscription(String, "/elevator/cabinet_cmd", self.on_cabinet_cmd, qos)

        # Gazebo entity state service (provided by gazebo_ros_state plugin)
        self.set_state_cli = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        # Add this alongside your other publishers
        self.status_publisher = self.create_publisher(String, "/elevator/status", 10)

        # Names in Gazebo after spawning the SDF model.
        self.model_name = "elevator"
        self.door_blue_link_name = "elevator::door_blue_link"
        self.door_black_link_name = "elevator::door_black_link"
        self.cabinet_door_link_name = "elevator::cabinet_door_link"
        self.door_blue_joint = "door_blue_slide_joint"
        self.door_black_joint = "door_black_slide_joint"
        self.cabinet_joint = "cabinet_door_slide_joint"

        self.current_floor = 1
        self.target_floor = 1
        self.position_z = self.floor_to_height(self.current_floor)
        self.moving = False
        # Door state: single "open amount" that drives both panels symmetrically.
        # 0.0 = closed (panels meet at center), door_open_distance = open (half-open by default).
        self.door_open = False
        self.door_open_amount = 0.0
        self.door_open_target = 0.0
        self.cabinet_open = False
        self.emergency_active = False
        self.last_move_time = self.get_clock().now()
        self._last_motion_update_ns = self.get_clock().now().nanoseconds
        self._last_visual_update_ns = 0
        self.door_timer: Optional[rclpy.timer.TimerBase] = None

        # Drive motion with real dt (timer jitter-safe)
        self.create_timer(0.02, self.update_motion)
        self.create_timer(1.0 / state_rate, self.publish_state)
        # ADD THESE LINES HERE:
        self.get_logger().info('Waiting 2 seconds for Gazebo to spawn the elevator...')
        time.sleep(2.0) 
        self.get_logger().info('Elevator controller ready.')
        self.reset_srv = self.create_service(Trigger, '/elevator/reset_system', self.reset_callback)
     
    def reset_callback(self, request, response):
        self.get_logger().info("Technician reset received.")
        self.emergency_active = False
        self.close_cabinet()
        self.status_publisher.publish(String(data="System Reset - Standing by"))
        response.success = True
        response.message = "Elevator reset successfully."
        return response

    # Conversion helpers
    def floor_to_height(self, floor: int) -> float:
        return (floor - 1) * self.height_per_floor

    def on_floor_request(self, msg: Int32) -> None:
        requested = int(msg.data)
        if requested < 1 or requested > self.floors:
            self.get_logger().warn(f"Invalid floor request {requested}, allowed 1..{self.floors}")
            return
        if self.emergency_active:
            self.get_logger().warn("Ignoring floor request during emergency.")
            return
        self.target_floor = requested
        if self.target_floor != self.current_floor:
            self.moving = True
            self.close_door()
            self.get_logger().info(f"Moving to floor {self.target_floor}")
            self.status_publisher.publish(String(data=f"Moving to floor {self.target_floor}"))

    def on_help_request(self, msg: Bool) -> None:
        if msg.data:
            self.get_logger().warn("Manual help requested; entering emergency mode.")
            self.emergency_active = True
            self.open_cabinet()

    def on_cabinet_cmd(self, msg: String) -> None:
        if msg.data.lower() == "open":
            self.open_cabinet()
        elif msg.data.lower() == "close":
            self.close_cabinet()

    # Motion loop
    def update_motion(self):
        # Use measured dt to keep motion deterministic across run-to-run timer jitter.
        now_ns = self.get_clock().now().nanoseconds
        dt = (now_ns - self._last_motion_update_ns) / 1e9
        self._last_motion_update_ns = now_ns
        # Clamp dt to avoid huge jumps if the callback stalls.
        if dt < 0.0:
            dt = 0.0
        elif dt > 0.2:
            dt = 0.2

        # Even during emergency mode, keep door animation + visuals updating.
        if self.emergency_active:
            self.moving = False
            self.update_door(dt)
            self.apply_visual_state()
            return

        target_z = self.floor_to_height(self.target_floor)
        delta = target_z - self.position_z

        # Diagnostic logging to help debug movement
        self.get_logger().debug(f"update_motion: current_z={self.position_z:.3f} target_z={target_z:.3f} delta={delta:.3f} moving={self.moving}")

        if math.fabs(delta) < 0.01:
            if self.moving:
                self.current_floor = self.target_floor
                self.moving = False
                self.open_door_temporarily()
                self.get_logger().info(f"Arrived at floor {self.current_floor}")
                self.status_publisher.publish(String(data=f"Arrived at floor {self.current_floor}"))
            self.position_z = target_z
            self.update_door(dt)
            self.apply_visual_state()
            return

        self.moving = True
        direction = 1.0 if delta > 0 else -1.0
        step = direction * self.speed * dt
        if abs(step) > abs(delta):
            step = delta
        self.position_z += step
        self.last_move_time = self.get_clock().now()

        self.get_logger().info(f"Moving cabin: step={step:.3f} new_z={self.position_z:.3f}")
        self.update_door(dt)
        self.apply_visual_state()

    def update_door(self, dt: float) -> None:
        """Animate the door open amount smoothly toward its target."""
        if dt <= 0.0:
            return

        # Clamp to limits.
        target = max(0.0, min(self.door_open_distance, float(self.door_open_target)))
        cur = float(self.door_open_amount)

        if abs(target - cur) < 1e-4:
            self.door_open_amount = target
        else:
            max_step = max(0.0, self.door_speed) * dt
            if target > cur:
                self.door_open_amount = min(target, cur + max_step)
            else:
                self.door_open_amount = max(target, cur - max_step)

        # Boolean state for telemetry: consider "open" once we're mostly open.
        self.door_open = self.door_open_amount > (0.95 * self.door_open_distance)

    def apply_visual_state(self) -> None:
        """Push the current logical state into Gazebo visuals."""
        # Gazebo's GUI doesn't "listen" to /elevator/state; it only shows what Gazebo simulates.
        # If nothing consumes our trajectory commands, the GUI will remain static.
        if self.visual_control_via_entity_state:
            now_ns = self.get_clock().now().nanoseconds
            if self.visual_update_rate > 0:
                min_period_ns = int(1e9 / self.visual_update_rate)
                if (now_ns - self._last_visual_update_ns) < min_period_ns:
                    return
            self._last_visual_update_ns = now_ns
            self.set_model_height(self.position_z)
            # Two doors: move symmetrically in the cabin frame.
            # Closed centers: blue=-0.4, black=+0.4. Opening moves them outward by door_open_amount.
            self.set_link_pose_in_cabin(
                self.door_blue_link_name,
                x=0.8,
                y=-0.4 - float(self.door_open_amount),
                z=1.0,
            )
            self.set_link_pose_in_cabin(
                self.door_black_link_name,
                x=0.8,
                y=0.4 + float(self.door_open_amount),
                z=1.0,
            )
        else:
            self.set_joint_position("cabin_guide_joint", self.position_z)

    def set_link_pose_in_cabin(self, scoped_link_name: str, x: float, y: float, z: float) -> None:
        """Set a link pose relative to the cabin link."""
        if not self.set_state_cli.service_is_ready():
            if not self.set_state_cli.wait_for_service(timeout_sec=0.1):
                self.get_logger().warn_once("Waiting for /gazebo/set_entity_state service...")
                return

        state = EntityState()
        state.name = scoped_link_name
        state.pose.position.x = float(x)
        state.pose.position.y = float(y)
        state.pose.position.z = float(z)
        state.pose.orientation.x = 0.0
        state.pose.orientation.y = 0.0
        state.pose.orientation.z = 0.0
        state.pose.orientation.w = 1.0
        state.reference_frame = "elevator::cabin_link"

        req = SetEntityState.Request()
        req.state = state
        self.set_state_cli.call_async(req)

    def set_model_height(self, z: float) -> None:
        """Move the whole elevator model in Gazebo by setting its pose."""
        if not self.set_state_cli.service_is_ready():
            if not self.set_state_cli.wait_for_service(timeout_sec=0.1):
                self.get_logger().warn_once("Waiting for /gazebo/set_entity_state service...")
                return

        state = EntityState()
        state.name = self.model_name
        state.pose.position.x = 0.0
        state.pose.position.y = 0.0
        state.pose.position.z = float(z) + self.model_pose_z_offset
        state.pose.orientation.x = 0.0
        state.pose.orientation.y = 0.0
        state.pose.orientation.z = 0.0
        state.pose.orientation.w = 1.0
        state.reference_frame = "world"

        req = SetEntityState.Request()
        req.state = state
        self.set_state_cli.call_async(req)


    def set_joint_position(self, joint_name: str, position: float):
        """Move the elevator joint using the trajectory controller."""
        joint_trajectory = JointTrajectory()
        joint_trajectory.header.stamp = self.get_clock().now().to_msg()
        joint_trajectory.header.frame_id = ""
        # Ensure joint name matches controller joint entries (use model scoped name)
        if "::" in joint_name:
            traj_name = joint_name
        else:
            traj_name = f"{self.model_name}::{joint_name}"

        joint_trajectory.joint_names = [traj_name]
        point = JointTrajectoryPoint()
        point.positions = [position]
        point.time_from_start = DurationMsg(sec=1, nanosec=0)
        joint_trajectory.points = [point]

        # Publish to the joint command topic for the controller
        self.joint_command_pub.publish(joint_trajectory)
        self.get_logger().debug(f"Published JointTrajectory to {self.joint_command_pub.topic}: {traj_name} -> {position}")

    # Door control
    def open_door_temporarily(self) -> None:
        self.open_door()
        if self.door_timer:
            self.door_timer.cancel()
        self.door_timer = self.create_timer(self.door_open_time, self.close_door_once)

    def close_door_once(self) -> None:
        if self.door_timer:
            self.door_timer.cancel()
            self.door_timer = None
        self.close_door()

    def open_door(self):
        # Command the doors to open and let update_door() animate it.
        self.door_open_target = self.door_open_distance

    def close_door(self):
        # Command the doors to close (back to 0.0).
        self.door_open_target = 0.0

    def open_cabinet(self):
        self.cabinet_open = True
        if self.visual_control_via_entity_state:
            self.set_joint(self.cabinet_joint, 0.35)
        else:
            self.set_joint_position(self.cabinet_joint, 1.2)

    def close_cabinet(self):
        self.cabinet_open = False
        if self.visual_control_via_entity_state:
            self.set_joint(self.cabinet_joint, 0.0)
        else:
            self.set_joint_position(self.cabinet_joint, 0.0)



    def set_joint(self, joint_name: str, position: float) -> None:
        """Move child links via /gazebo/set_entity_state for sliding motion."""
        if not self.set_state_cli.service_is_ready():
            return

        if joint_name == self.cabinet_joint:
            state = EntityState()
            state.name = self.cabinet_door_link_name
            
            # SLIDING LOGIC: 
            # Ensure X, Y, Z logic matches your SDF requirements
            state.pose.position.x = -0.69
            state.pose.position.y = float(position) 
            state.pose.position.z = 1.0  
            
            state.pose.orientation.w = 1.0
            state.reference_frame = "elevator::cabin_link"

            req = SetEntityState.Request()
            req.state = state
            self.set_state_cli.call_async(req)

    def _quaternion_from_rpy(self, roll: float, pitch: float, yaw: float):
        """Convert roll, pitch, yaw to quaternion (x, y, z, w)."""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)

        w = cy * cr * cp + sy * sr * sp
        x = cy * sr * cp - sy * cr * sp
        y = cy * cr * sp + sy * sr * cp
        z = sy * cr * cp - cy * sr * sp
        return (x, y, z, w)

    def publish_state(self) -> None:
        state = {
            "current_floor": self.current_floor,
            "target_floor": self.target_floor,
            "position_z": round(self.position_z, 2),
            "moving": self.moving,
            "door_open": self.door_open,
            "cabinet_open": self.cabinet_open,
            "emergency": self.emergency_active,
            "timestamp": self.get_clock().now().to_msg().sec,
        }
        msg = String()
        msg.data = json.dumps(state)
        self.state_pub.publish(msg)

def main(args=None) -> None:
    rclpy.init(args=args)
    node = ElevatorController()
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


