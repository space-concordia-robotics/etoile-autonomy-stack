# Vendored Livox ROS Driver 2

This directory is Livox ROS Driver 2 from https://github.com/Livox-SDK/livox_ros_driver2, version 1.2.8. The driver is MIT licensed; see `LICENSE.txt`.

Local changes so a normal ROS 2 Jazzy `colcon build` works in this repository:

- `package.xml` is the ROS 2 package manifest.
- `launch/` holds the ROS 2 launch files.
- CMake defaults `DISTRO_ROS` from `$ROS_DISTRO`.
- CMake finds Livox-SDK2 in `/usr/local` and in `$HOME/.local`.
- CMake installs `launch/` with the rest of the package share files.

Etoile bringup, network config, and RViz live in the `sensors` package.
