import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool, Float32
from rich.live import Live
from rich.layout import Layout
from rich.panel import Panel
from rich.table import Table
from rich.console import Console
from datetime import datetime

class ElevatorDashboard(Node):
    def __init__(self):
        super().__init__('dashboard_node')
        
        # State Data
        self.current_floor = "0"
        self.status = "IDLE"
        self.emergency = False
        self.last_msg = "System Booting..."
        
        # Subscribers
        self.create_subscription(String, '/elevator/status', self.status_cb, 10)
        self.create_subscription(Bool, '/elevator/emergency_button', self.emergency_cb, 10)
        
        # UI Setup
        self.console = Console()
        self.layout = Layout()
        
    def status_cb(self, msg):
        raw_text = str(msg.data)
        self.last_msg = raw_text
        data_lower = raw_text.lower()
        
        # 1. Extract Floor (Your existing working logic)
        import re
        numbers = re.findall(r'\d+', raw_text)
        if numbers:
            self.current_floor = str(numbers[0])
        
        # 2. AUTO-RESET Emergency Flag
        # If the controller says "Reset" or starts "Moving", 
        # it means a technician fixed it!
        if "reset" in data_lower or "moving" in data_lower:
            self.emergency = False  # This stops the red blinking
        
        # 3. Update Status Text
        if "moving" in data_lower:
            self.status = "MOVING"
        elif "arrived" in data_lower:
            self.status = "STATIONARY"
        elif "reset" in data_lower:
            self.status = "IDLE"
            
        # 4. Emergency Override
        if self.emergency:
            self.status = "EMERGENCY"

    def emergency_cb(self, msg):
        self.emergency = msg.data
        if self.emergency:
            self.status = "EMERGENCY"

    def generate_layout(self):
        # Create the Header
        header = Panel(f"Elevator Control Center | {datetime.now().strftime('%H:%M:%S')}", style="bold white on blue")
        
        # Create Status Info
        status_style = "bold red blink" if self.emergency else "bold green"
        status_info = Table.grid(expand=True)
        status_info.add_row("Current Floor:", f"[bold cyan][ {self.current_floor} ][/]")
        status_info.add_row("System Status:", f"[{status_style}][ {self.status} ][/]")
        
        # Log Panel
        log_panel = Panel(self.last_msg, title="Latest Event", border_style="yellow")
        
        # Build Layout
        self.layout.split(
            Layout(header, name="header", size=3),
            Layout(name="main")
        )
        self.layout["main"].split_row(
            Layout(Panel(status_info, title="Monitoring"), name="stats"),
            Layout(log_panel, name="logs")
        )
        return self.layout

def main(args=None):
    rclpy.init(args=args)
    node = ElevatorDashboard()
    
    with Live(node.generate_layout(), refresh_per_second=4, screen=True) as live:
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
                live.update(node.generate_layout())
        except KeyboardInterrupt:
            pass
        finally:
            if rclpy.ok():
                node.destroy_node()
                rclpy.shutdown()
