# Elevator Assistance System (ROS 2 Humble + Gazebo Classic)

This package simulates a basic multi-floor elevator plus an “assistance” layer:
- **Elevator movement** between floors (by setting the model pose in Gazebo)
- **Door + emergency cabinet** actuation (by setting joint positions in Gazebo)
- **Monitoring** for “stuck” behavior
- **Emergency handling** (alerts + reassurance + cabinet open)

## Dependencies (Ubuntu 22.04 / ROS 2 Humble)

Install (minimum):

```bash
sudo apt update
sudo apt install -y ros-humble-gazebo-ros-pkgs
```

If `ros2` isn’t found, you didn’t source ROS:

```bash
source /opt/ros/humble/setup.bash
```

## Build

```bash
cd ~/finalrobo/elevator_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select elevator_assistance_system
source install/setup.bash
```

## Run

```bash
ros2 launch elevator_assistance_system sim_launch.py
```

## Notes / Common errors

- If you see `Service /spawn_entity unavailable. Was Gazebo started with GazeboRosFactory?`
  - Ensure `ros-humble-gazebo-ros-pkgs` is installed.
  - Ensure you launch via `ros2 launch ... sim_launch.py` (it starts Gazebo via `gazebo_ros` so the factory plugin is loaded).

