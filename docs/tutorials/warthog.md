# Clearpath Warthog

The Warthog (W200) is the large robot in this project: 1.5 m long, 590 kg as modelled, with 0.6 m wheels. It
needs the same steps as the [Jackal tutorial](jackal.md), with different numbers. A ready `warthog_ros.usda`
was made with the scripted route below and validated in W3 and W6 ([Validation](../validation.md)).

![Warthog W6](../assets/media/warthog_w6_terrain.gif){ loading=lazy width="49%" }
![Warthog W6 tree](../assets/media/warthog_w6_tree.gif){ loading=lazy width="49%" }

## Run it

```bash
pixi run sim w6 warthog s2 rviz:=true
pixi run teleop                                   # second terminal
pixi run smoke                                    # or: automated drive check (PASS/FAIL)
```

## Building it in the GUI: what differs from the Jackal

```bash
pixi run description warthog      # terminal 1
pixi run isaacsim                 # terminal 2
```

Then follow the [Jackal tutorial](jackal.md) with `robots/warthog/usd` as the import folder and these values:

| Step | Jackal | Warthog |
|---|---|---|
| wheel joints | `front_left_wheel_joint` … | same names |
| wheel radius | 0.098 m | 0.305 m |
| distance between wheels (track) | 0.376 m | 1.136 m |
| wheel drive Max Force | 40 N·m | 600 N·m (heavier robot, larger wheels) |
| camera Translate | (0.22, 0, 0.228) | (0.71, 0, 0.56) |
| LiDAR Translate | (0, 0, 0.268) | (0, 0, 0.63) |
| `cmd_vel` top speed | ~2 m/s | ~4 m/s |

The Warthog's wheels hang from rocker links, so in the URDF their joint origins are not at the chassis sides.
Measure the track in Isaac Sim instead. Select a left and a right wheel link: the Property panel shows their
world positions, and the track is the difference in y.

## Scripted route (optional)

`tools/robot_ros2_setup.py` does steps 2–5 of the tutorial in one command. It finds the wheel joints, measures
radius and track, mounts an IMU, an RGB-D camera and an OS1 LiDAR, and writes the same kind of graphs. It is how
the shipped `warthog_ros.usda` was made:

```bash
pixi run description warthog &
$ISAAC_SIM_PATH/python.sh tools/import_urdf_from_ros.py --out-dir robots/warthog/usd     # = File ▸ Import from ROS2 URDF Node
$ISAAC_SIM_PATH/python.sh tools/robot_ros2_setup.py robots/warthog/usd/warthog/warthog.usda \
    robots/warthog/warthog_ros.usda --max-speed 4.0
```

Prefer the GUI for a new robot: you see every choice, and the result is the same. Details of the script are in
[Scripted robot setup](../ros2/robot-setup.md).
