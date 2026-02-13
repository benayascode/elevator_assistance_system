#!/usr/bin/env python3
"""
Keyboard Emergency Node - Listens for 'e' key press to trigger emergency button.
This simulates a passenger pressing the emergency button inside the elevator cabin.
"""
import threading
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool

try:
    from pynput import keyboard
    PYNPUT_AVAILABLE = True
except ImportError:
    PYNPUT_AVAILABLE = False
    import select
    import tty
    import termios


class KeyboardEmergencyNode(Node):
    """Listens for keyboard input to trigger emergency button."""

    def __init__(self) -> None:
        super().__init__("keyboard_emergency_node")
        
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        
        # Publisher to send button press events
        self.button_pub = self.create_publisher(Bool, "/elevator/emergency_button", qos)
        
        self.emergency_key = 'e'
        self.listener = None
        self.keyboard_thread = None
        self.running = True
        
        if PYNPUT_AVAILABLE:
            self.get_logger().info("Using pynput for keyboard input")
            self.start_pynput_listener()
        else:
            self.get_logger().warn("pynput not available, using stdin input (press 'e' + Enter)")
            self.get_logger().info("To install pynput: pip3 install pynput")
            self.start_stdin_listener()
        
        self.get_logger().info(f"Keyboard emergency node ready. Press '{self.emergency_key}' key to trigger emergency!")

    def start_pynput_listener(self):
        """Start keyboard listener using pynput library."""
        def on_press(key):
            try:
                if hasattr(key, 'char') and key.char == self.emergency_key:
                    self.trigger_emergency()
            except AttributeError:
                # Special keys don't have char attribute
                pass

        def on_release(key):
            # Stop listener on ESC key
            if key == keyboard.Key.esc:
                return False

        self.listener = keyboard.Listener(on_press=on_press, on_release=on_release)
        self.listener.start()

    def start_stdin_listener(self):
        """Start robust stdin-based keyboard listener."""
        def stdin_reader():
            # Save terminal settings
            old_settings = termios.tcgetattr(sys.stdin)
            try:
                # Set terminal to raw mode to catch keys instantly
                tty.setcbreak(sys.stdin.fileno())
                self.get_logger().info("KEYBOARD LISTENER ACTIVE: Press 'e' now.")
                
                while self.running:
                    # Check if there is data waiting in stdin
                    if select.select([sys.stdin], [], [], 0.1)[0]:
                        char = sys.stdin.read(1)
                        if char.lower() == self.emergency_key:
                            self.trigger_emergency()
            except Exception as e:
                self.get_logger().error(f"Error: {e}")
            finally:
                # Restore terminal settings
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

        self.keyboard_thread = threading.Thread(target=stdin_reader, daemon=True)
        self.keyboard_thread.start()

    def trigger_emergency(self):
        """Publish emergency button press."""
        msg = Bool()
        msg.data = True
        self.button_pub.publish(msg)
        self.get_logger().warn(f"EMERGENCY BUTTON PRESSED! (Key '{self.emergency_key}' detected)")

    def destroy_node(self):
        """Clean up resources."""
        self.running = False
        if self.listener:
            self.listener.stop()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = KeyboardEmergencyNode()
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
