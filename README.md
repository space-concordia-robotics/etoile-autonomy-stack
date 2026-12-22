# Etoile Autonomy Stack

Autonomy software for Etoile, the Space Concordia Robotics rover. This repository covers perception, state estimation, navigation, and mission execution for the URC 2027 autonomy mission.

## Environment

Development targets ROS 2 Jazzy on Ubuntu 24.04. Each package is a directory at the repository root. Package READMEs hold the detail for that package.

## Install dependencies

ROS 2 Jazzy must already be installed. From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths . --ignore-src -r -y --rosdistro jazzy
```

`rosdep` installs every package listed in the `package.xml` files. That includes Gazebo (`ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`), ros2_control, and the chassis runtime libraries. Livox-SDK2 is not in rosdep. Install it before building the Mid-360s driver.

Then build and source the workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Source `install/setup.bash` in every new terminal.

Joystick teleop lives in `operator_control`. The package README covers VKB and PS4 launch next to Gazebo.

Gazebo test worlds live in `sim_worlds`. That package README covers `flat_pad`, `terrain_chassis`, `obstacle_field`, and `route_hill`.

The Livox Mid-360s driver and the TransducerM IMU live in `sensors`. That package README covers the lidar Ethernet address, the IMU serial port, and launch.

## License

Etoile Autonomy Stack is free software under the [GNU General Public License v3.0 or later](LICENSE). Copyright (C) 2026 Space Concordia Robotics.
