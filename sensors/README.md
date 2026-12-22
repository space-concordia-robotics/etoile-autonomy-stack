# sensors

Bringup for Etoile sensors. The devices are the Livox Mid-360s lidar and the TransducerM IMU.

The official Livox ROS Driver 2 lives in `livox_ros_driver2`. This package holds the rover JSON, launch file, and RViz config. The driver publishes `sensor_msgs/PointCloud2` on `/livox/lidar` and `sensor_msgs/Imu` on `/livox/imu`.

The TransducerM driver lives in `transducer-imu` (`tm_imu`). This package holds the rover serial-port YAML and launch file. The driver publishes `sensor_msgs/Imu` on `/imu_data`, plus magnetic field and roll-pitch-yaw on `/imu_data_mag` and `/imu_data_rpy`.

## Network

The Mid-360s uses a static address `192.168.1.1XX`, where `XX` is the last two digits of the serial number. This unit ends in `28`, so [`config/mid360s.json`](config/mid360s.json) uses `192.168.1.128`. If you swap lidars, set `lidar_configs[0].ip` to the new address.

Keep the lidar LAN on `192.168.1.0/24` for the laptop, the Jetson switch, and a router. The sensor does not use DHCP. Each computer that runs the driver needs its own static address on that subnet:

| Machine | Example address |
|---|---|
| Laptop | `192.168.1.50` |
| Jetson | `192.168.1.5` |
| Lidar | `192.168.1.128` |

Launch defaults to `host_ip:=auto`. It finds the local `192.168.1.x` address and writes that into a runtime copy of the JSON. Pass `host_ip:=192.168.1.5` if a machine has more than one address on the subnet.

Laptop or Jetson Ethernet:

```bash
sudo nmcli connection modify "Wired connection 1" \
    ipv4.method manual \
    ipv4.addresses 192.168.1.50/24 \
    ipv4.never-default yes
sudo nmcli connection up "Wired connection 1"
```

Use `192.168.1.5/24` on the Jetson. An unmanaged switch is enough when every device already has a static `192.168.1.x` address.

A router works only when its LAN is also `192.168.1.0/24`, or when the host keeps a secondary `192.168.1.x` address beside the router address. If the router is `192.168.0.1` or a campus DHCP network, the lidar stays on `192.168.1.128` and will not join that LAN. Put the lidar and the computer on the isolated `192.168.1.0/24` side of the switch.

Only one computer should run the driver at a time. The lidar sends point cloud and IMU packets to the host IP in the runtime config. Keep the JSON free of comments; the Livox parser rejects them.

## Mid-360s IMU

The Mid-360s IMU is published on `/livox/imu` at about 200 Hz:

```bash
ros2 topic hz /livox/imu
ros2 topic echo /livox/imu --once
```

Leave the lidar still and check that `linear_acceleration.z` is near `9.8` and the gyro values are near zero. Tilt or rotate the unit and confirm the accel and gyro axes change.

## Run

Install Livox-SDK2 from https://github.com/Livox-SDK/Livox-SDK2, then build and source the workspace. Power the lidar, connect Ethernet, and launch:

```bash
ros2 launch sensors mid360s.launch.py
```

RViz opens with Fixed Frame `livox_frame` and the `/livox/lidar` cloud. The same launch works on the laptop or the Jetson after that machine has a `192.168.1.x` address. To run the driver without RViz:

```bash
ros2 launch sensors mid360s.launch.py rviz:=false
```

If the driver prints `Init lds lidar fail!`, the JSON path, host IP, or SDK library is wrong. If init succeeds but `/livox/lidar` stays empty, the lidar IP in the JSON does not match the unit, or the Ethernet link is down.

## TransducerM IMU

The IMU is a USB serial device. On the rover it enumerates as `/dev/ttyACM0`, which is the port in [`config/transducer.yaml`](config/transducer.yaml). If the unit shows up as `/dev/ttyUSB0` or another ACM device, set `imu_port` to that path. The user running the driver needs permission on the serial device (`dialout` is the usual group).

```bash
ls -l /dev/ttyACM0 /dev/ttyUSB*
ros2 launch sensors transducer_imu.launch.py
```

Pass another YAML if the port differs:

```bash
ros2 launch sensors transducer_imu.launch.py config_file:=/path/to/transducer.yaml
```

The node publishes at the rate set by `timer_period` (5 ms in the rover YAML):

```bash
ros2 topic hz /imu_data
ros2 topic echo /imu_data --once
```

Leave the IMU still and check that the gravity axis of `linear_acceleration` is near `9.8` and the gyro values are near zero. `/imu_data.orientation` is built from `/imu_data_rpy`. In RViz, set Fixed Frame to `world` and enable the TF display: the `imu` axes should follow the unit when you tilt or yaw it. If the node prints `Error while opening port`, the YAML port does not match the device, or the process cannot open it. Restart the launch after rebuilding so RViz picks up the new orientation.
