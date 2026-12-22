# Vendored TransducerM IMU driver

This directory is the `tm_imu` ROS 2 package from the Space Concordia hardware stacks. The copies in `ik-arm-hardware` and `can-system-integration` were identical at commit `e394341` (`Some additional code cleanup for the transducer imu`, 2026-05-17). The package is Apache 2.0 licensed.

Local changes so a normal ROS 2 Jazzy `colcon build` works in this repository:

- CMake defaults `CMAKE_CXX_STANDARD` to 23. The upstream file asked for 26, which GCC 13 on Ubuntu 24.04 rejects.
- `/imu_data.orientation` and the `world` → `imu` TF are filled from the device RPY packets. The vendored node published accel and gyro, but left orientation at the identity quaternion, so RViz could not track attitude. Pitch and yaw signs default to `-1` so the TF follows physical motion.

Etoile serial-port config and launch live in the `sensors` package.
