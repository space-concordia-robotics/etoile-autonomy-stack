# sim_worlds

Gazebo Harmonic worlds for Etoile simulation tests. Each world directory holds the SDF, a `world.yaml` spawn and goal record, and any heightmap textures.

The rover model and chassis launch stay in `rover_description` and `rover_chassis`. This package only owns the worlds and the launch that selects one.

## Worlds

| World | Use |
|---|---|
| `flat_pad` | 20 m pad with a 1 m grid. Bring-up, teleop, and odometry. |
| `terrain_chassis` | 4 m wide 5°, 10°, 15°, and 20° ramps in different colours, a 10 cm step, a 15 cm rock, and a washboard. Ramp lips sit 2 cm into the floor. |
| `obstacle_field` | Walled lidar course with a maze on the east side. The straight path is blocked, and the goal sits behind gates, dead ends, and scattered obstacles. |
| `route_hill` | 180 m MDRS crop. Spawn is on the low ground at the bottom of the hill. |

`route_hill` uses the fused MDRS square-mile DEM crop whose south-west corner is map `(1005, 243)` in the 1700 m frame. The committed heightmap is enough to launch. Rebuild it only when the source TIF is available:

```bash
ros2 run sim_worlds generate_route_hill
```

The default source path is the fused elevation raster in the `autonomy-nav2` workspace. Pass `--elevation` if that file lives elsewhere.

## Run

```bash
ros2 launch sim_worlds sim_world.launch.py
ros2 launch sim_worlds sim_world.launch.py world:=terrain_chassis
ros2 launch sim_worlds sim_world.launch.py world:=obstacle_field drive:=diff
ros2 launch sim_worlds sim_world.launch.py world:=route_hill
```

Spawn pose comes from that world's `world.yaml`. Override it with `x`, `y`, `z`, and `yaw`. `headless:=true` starts the Gazebo server without the GUI.

Keyboard, VKB, and PS4 teleop still use `use_sim_time:=true`, as in the `rover_chassis` and `operator_control` READMEs.
