from pathlib import Path
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_path = Path(__file__).resolve().parent.parent
    world_path = pkg_path / "worlds" / "elevator_world.world"
    model_path = pkg_path / "models" / "elevator" / "model.sdf"

    gazebo_ros_share = get_package_share_directory("gazebo_ros")
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros_share, "launch", "gazebo.launch.py")),
        launch_arguments={
            "world": str(world_path),
            "verbose": "true",
        }.items(),
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "elevator",
            "-file", str(model_path),
            "-x", "0", "-y", "0", "-z", "0",
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            gazebo_launch,
            TimerAction(period=2.0, actions=[spawn_entity]),
            
            Node(
                package="elevator_assistance_system",
                executable="elevator_controller_node",
                name="elevator_controller_node",
                output="screen",
                parameters=[str(pkg_path / "config" / "params.yaml"), {"use_sim_time": True}],
            ),
            Node(
                package="elevator_assistance_system",
                executable="elevator_monitor_node",
                name="elevator_monitor_node",
                output="screen",
                parameters=[str(pkg_path / "config" / "params.yaml"), {"use_sim_time": True}],
            ),
            Node(
                package="elevator_assistance_system",
                executable="user_request_node",
                name="user_request_node",
                output="screen",
                parameters=[str(pkg_path / "config" / "params.yaml"), {"use_sim_time": True}],
            ),
            Node(
                package="elevator_assistance_system",
                executable="emergency_handler_node",
                name="emergency_handler_node",
                output="screen",
                parameters=[{"use_sim_time": True}],
            ),
            Node(
                package="elevator_assistance_system",
                executable="emergency_button_node",
                name="emergency_button_node",
                output="screen",
                parameters=[{"use_sim_time": True}],
            ),
            Node(
                package="elevator_assistance_system",
                executable="keyboard_emergency_node",
                name="keyboard_emergency_node",
                output="screen",
                prefix="xterm -e",
                parameters=[{"use_sim_time": True}],
            ),
            # --- THE VOICE NODE IS CORRECTLY PLACED HERE ---
            Node(
                package='elevator_assistance_system',
                executable='voice_assistant_node',
                name='voice_assistant_node',
                output='screen',
                parameters=[{"use_sim_time": True}] # Added for sim sync
            ),
            Node(
                package='elevator_assistance_system',
                executable='dashboard_node',
                name='dashboard_node',
                output='screen',
                prefix="xterm -hold -e", # Opens the dashboard in a separate window
                parameters=[{"use_sim_time": True}]
            ),
        ]
    )
