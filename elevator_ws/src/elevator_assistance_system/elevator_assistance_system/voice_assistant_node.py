import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
import pyttsx3
import threading

class VoiceAssistant(Node):
    def __init__(self):
        super().__init__('voice_assistant_node')
        
        # Initialize Speech Engine
        self.engine = pyttsx3.init()
        self.engine.setProperty('rate', 150)    # Speed of speech
        self.engine.setProperty('volume', 1.0) # Volume 0-1
        
        # Subscribers
        self.status_sub = self.create_subscription(String, '/elevator/status', self.status_callback, 10)
        self.emergency_sub = self.create_subscription(Bool, '/elevator/emergency_button', self.emergency_callback, 10)
        
        self.get_logger().info("Voice Assistant Node has started.")
        self.say("Voice system online.")

    def say(self, text):
        """Runs the speech in a separate thread so it doesn't block the ROS node."""
        def speak():
            self.engine.say(text)
            self.engine.runAndWait()
        threading.Thread(target=speak).start()

    def status_callback(self, msg):
        status_text = msg.data.lower()
        if "arrived at floor" in status_text:
            floor = status_text.split()[-1]
            self.say(f"Arrived at floor {floor}. Doors opening.")
        elif "moving to floor" in status_text:
            floor = status_text.split()[-1]
            self.say(f"Moving to floor {floor}.")

    def emergency_callback(self, msg):
        if msg.data is True:
            self.say("Emergency detected. Help is on the way. Please remain calm. Opening storage cabinet now.")

def main(args=None):
    rclpy.init(args=args)
    node = VoiceAssistant()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
