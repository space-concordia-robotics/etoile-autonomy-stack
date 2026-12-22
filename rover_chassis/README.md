# rover_chassis

Turns a body twist into steering angles and wheel speeds for the Etoile rover.

The robot model stays in `rover_description`. That package's `control` directory is the ros2_control hardware block the URDF includes. This package is the command that runs on top of those joints.

Two layouts are active. Both publish four steering positions and four wheel speeds, ordered front-left, front-right, back-left, back-right.

- `ackermann` (the default) steers the front wheels and holds the rear wheels straight.
- `diff` holds every steering joint at zero and skid-steers.

A later double-Ackermann layout, including counter-steer, fills the rear steering angles on this same command path. `Ackermann::front_steering` in `include/rover_chassis/ackermann.hpp` is the function that layout replaces.

## Run

```bash
ros2 launch rover_chassis gazebo.launch.py
ros2 launch rover_chassis gazebo.launch.py drive:=diff
```

Named test worlds live in `sim_worlds`. The default is the 20 m `flat_pad`:

```bash
ros2 launch sim_worlds sim_world.launch.py
ros2 launch sim_worlds sim_world.launch.py world:=terrain_chassis
ros2 launch sim_worlds sim_world.launch.py world:=obstacle_field drive:=diff
ros2 launch sim_worlds sim_world.launch.py world:=route_hill
```

In another sourced terminal, drive with the keyboard teleop. Hold a drive key to move; releasing it publishes a stop. Idle teleop sends no `cmd_vel`. `j` and `l` spin in place: `linear.x` is zero, so differential drive runs one side forward and the other side reverse at the same wheel speed.

```bash
ros2 run rover_chassis teleop_keyboard --ros-args -p use_sim_time:=true
```

VKB and PS4 teleop live in `operator_control`. Those nodes publish the same `/chassis_drive/cmd_vel` and `/chassis_drive/drive_mode` topics. See that package README for launch commands.

## Behaviour

`drive:=ackermann` needs a minimum turning radius of 2.0 m at the rear-axle centre (inner front wheel about 31°). A tighter yaw request is clamped. A pure rotation command pre-steers the front wheels without moving, and a zero command keeps the current steering. Use `u`/`o` to zigzag while rolling. Odometry comes from the rear wheels and is published on `/chassis_drive/odom` as `odom` -> `rover_origin`.

`drive:=diff` uses the same skid-steer mix as the working rover: both left wheels share one speed, both right wheels share the other. `j` or `l` is a tank spin, with the two sides equal and opposite. `a` latches a left pivot (left side holds, right side drives) and `d` latches a right pivot. Hold `j` or `l` to move in a latched pivot. Drive mode is published on `/chassis_drive/drive_mode` as `0` normal, `1` pivot left, `2` pivot right.

`linear.y` is unused in both layouts. Each motor has a sign in [`config/chassis_drive.yaml`](config/chassis_drive.yaml): `1` keeps the joint command, `-1` reverses it. The same sign converts measured joints back to body frame. The left wheel axes point along −y, so `signs.front_left_wheel` and `signs.back_left_wheel` are `-1`. Flip a rear motor by changing that one value.

The node layout names are `ackermann` and `diff`. Wheel speed stays at zero until a steering measurement arrives, and the drive stops if `joint_states` goes stale. Shared numeric helpers live in `helpers`.

Wheel radius, wheelbase, track width, and the rear-axle position are constants in [`include/rover_chassis/geometry.hpp`](include/rover_chassis/geometry.hpp). Speed limits stay in the yaml. Drive wheels are capped at 160 rpm after the 64:1 gearbox. Steering commands slew at 9 rpm. The Ackermann alignment gate is wide enough that a left/right zigzag keeps rolling while the modules catch up.
