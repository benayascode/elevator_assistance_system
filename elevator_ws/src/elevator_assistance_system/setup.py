from setuptools import setup

package_name = "elevator_assistance_system"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/sim_launch.py"]),
        ("share/" + package_name + "/models/elevator", ["models/elevator/model.sdf", "models/elevator/model.config"]),
        ("share/" + package_name + "/worlds", ["worlds/elevator_world.world"]),
        ("share/" + package_name + "/config", ["config/params.yaml", "config/controllers.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Elevator Team",
    maintainer_email="student@example.com",
    description="Smart Elevator Assistance System simulation using ROS 2 Humble and Gazebo Classic.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "elevator_controller_node = elevator_assistance_system.elevator_controller_node:main",
            "elevator_monitor_node = elevator_assistance_system.elevator_monitor_node:main",
            "user_request_node = elevator_assistance_system.user_request_node:main",
            "emergency_handler_node = elevator_assistance_system.emergency_handler_node:main",
            "emergency_button_node = elevator_assistance_system.emergency_button_node:main",
            "keyboard_emergency_node = elevator_assistance_system.keyboard_emergency_node:main",
            "voice_assistant_node = elevator_assistance_system.voice_assistant_node:main",
            "dashboard_node = elevator_assistance_system.dashboard_node:main",
        ],
    },
)


