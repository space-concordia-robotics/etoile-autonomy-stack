# operator_control

Joystick teleop for the Etoile rover. VKB and PS4 nodes publish the same chassis commands as the keyboard teleop: `TwistStamped` on `/chassis_drive/cmd_vel` and drive mode on `/chassis_drive/drive_mode`.

Hold the deadman to move. Release publishes a stop burst, then idle teleop sends no command. A stale `/joy` stream holds a stop.

## Layouts

VKB button and axis indices live in [`operator_control/vkb_layout.py`](operator_control/vkb_layout.py). Confirm them with `joy_button_probe` before driving.

PS4 maps live in YAML so a PC and a Jetson can diverge later:

- [`config/ps4_layout_pc.yaml`](config/ps4_layout_pc.yaml)
- [`config/ps4_layout_jetson.yaml`](config/ps4_layout_jetson.yaml)

Both files currently use the common Linux DualShock 4 enumeration. Recalibrate a machine with `ps4_calibrate` and pass the generated file as `layout_file`.

## Run

Start the chassis, then launch one controller.

```bash
ros2 launch rover_chassis gazebo.launch.py
ros2 launch operator_control operator_control.launch.py controller:=vkb use_sim_time:=true
```

```bash
ros2 launch rover_chassis gazebo.launch.py drive:=diff
ros2 launch operator_control operator_control.launch.py controller:=ps4 host:=pc use_sim_time:=true
```

On the Jetson, set `host:=jetson`. Override the shipped map after calibration:

```bash
ros2 launch operator_control operator_control.launch.py \
    controller:=ps4 layout_file:=$HOME/.config/rover/ps4_layout.yaml
```

## VKB

- Hold `D1` to drive.
- `STICK_Y` is forward/back. `STICK_Z` is yaw.
- Hold `A4_LEFT` or `A4_RIGHT` to tank-spin.
- Press `A3_LEFT` or `A3_RIGHT` to latch a pivot. Press the same side again to return to normal.
- `TRIGGER_UP` is mild boost. `TRIGGER_DOWN` is high boost.

## PS4

- Hold `L1` to drive.
- Left stick Y is forward/back. Left stick X is yaw.
- `R1` is mild boost. `R2` is high boost.
- Drive mode stays normal.

## Probe and calibrate

```bash
ros2 run joy joy_node
ros2 run operator_control joy_button_probe
```

```bash
ros2 run joy joy_node --ros-args -p device_name:="Wireless Controller"
ros2 run operator_control joy_button_probe_ps4
ros2 run operator_control ps4_calibrate
```
