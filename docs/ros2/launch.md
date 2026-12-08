# Spawn launch file

`offroad_sim_bringup/spawn.launch.py` takes a **world**, a **robot** and a **spawn pose**, starts Isaac Sim,
places the robot on the terrain and presses Play. From then on the robot's own ROS 2 OmniGraphs (saved in the
robot USD) publish sensors and accept commands. The launch file does not need to know anything about the robot.

```bash
pixi run sim w3 warthog s2                                     # short form (tools/sim.sh)

ros2 launch offroad_sim_bringup spawn.launch.py world:=w3 robot:=warthog start:=s2      # same, inside pixi shell

ros2 launch offroad_sim_bringup spawn.launch.py \
    world_usd:=/any/where/w3_foothills_morning.usda robot_usd:=/any/where/my_robot.usd \
    x:=-40.0 y:=-38.5 yaw:=45.0                                # explicit files and pose
```

Names are looked up inside the repository: `world:=w3` → `worlds/w3*/w3*.usda`, `robot:=warthog` →
`robots/warthog/**/warthog_ros.usd[a]`, `start:=s2` → point `s2` of the world's
[`nav/experiments.yaml`](../worlds/experiments.md).

![Warthog in W6, driving](../assets/media/warthog_w6_terrain.gif){ loading=lazy }

## Arguments

| Argument | Default | Meaning |
|---|---|---|
| `world` | | world name or prefix in `worlds/` (`w2`, `w2_woodland_dry`) |
| `robot` | | robot name in `robots/` (`jackal`, `warthog`) |
| `start` | | spawn point `s1 … s8` from `nav/experiments.yaml` (position and heading) |
| `world_usd` | | instead of `world`: any world root file, or a USD you saved from it |
| `robot_usd` | | instead of `robot`: any robot USD with ROS 2 graphs ([how to make one](../tutorials/jackal.md)) |
| `x`, `y` | `start`, else the world spawn marker | spawn position in the world frame (m) |
| `yaw` | spawn marker heading | heading in degrees, counter-clockwise from +x |
| `z` | terrain + clearance | absolute height; by default the highest ground under the robot footprint + 5 cm |
| `robot_prim` | `/World/Robot` | where the robot is referenced in the stage |
| `headless` | `false` | `true`: no window (sensors still render) |
| `isaac_sim_path` | `$ISAAC_SIM_PATH`, then `~/isaacsim` | Isaac Sim install root |
| `rmw` | `rmw_fastrtps_cpp` | middleware for Isaac Sim (`rmw_fastrtps_cpp` or `rmw_cyclonedds_cpp`) |
| `duration` | `0` | stop after N simulated seconds (0 = until closed / Ctrl+C) |
| `no_eggs` | `false` | deactivate the optional `/World/EasterEggs` layer if a world has one |
| `rviz` | `false` | also start RViz2 with `use_sim_time` |

## What happens

```mermaid
sequenceDiagram
  participant L as ros2 launch
  participant S as run_isaac.py
  participant I as Isaac Sim (spawn_sim.py)
  L->>S: python3 run_isaac.py python.sh spawn_sim.py --world … --robot … --x … (env without pixi paths)
  S->>I: start in its own process group
  I->>I: enable isaacsim.ros2.bridge
  I->>I: open world root USD
  I->>I: reference robot at /World/Robot, z = ground(x, y) − lowest point + 5 cm
  I->>I: drop any PhysicsScene the robot brought along
  I->>I: pin the robot's world → odom transform to the spawn pose
  I->>I: add /clock publisher, press Play
  Note over I: robot OmniGraphs tick: /odom /tf /imu /camera/* /lidar/points ← /cmd_vel
  L-->>S: Ctrl+C / SIGTERM
  S->>I: SIGTERM to the group, SIGKILL after 20 s (also if the launch dies)
```

* **Ground height.** `spawn_sim.py` samples `nav/heightmap.npy` (same grid as the terrain collider) at 9 points
  under the robot footprint and uses the highest one, so no wheel starts inside a bump. If the world has no
  `nav/` folder (e.g. a flattened copy), it raycasts against the physics scene.
* **TF `world`.** The *Odometry Publisher* graph publishes `world → odom` as identity, which would put `world` at
  the robot's start. The launch sets it to the spawn pose, so TF `world` is the world's own frame: the frame of
  `nav/occupancy.yaml` and `nav/experiments.yaml`.
* **Units.** If the robot layer says `metersPerUnit = 0.01` but its geometry is already metre-sized (common for
  exported robots), it is left alone; a robot that really is in centimetres is scaled by 0.01.
* **Environment.** Isaac Sim gets the launch environment minus every pixi/conda path, so it loads its bundled
  ROS 2 libraries, and `RMW_IMPLEMENTATION` = `rmw`. Keep `ROS_DOMAIN_ID` the same everywhere.
* **Stopping.** Ctrl+C on the launch stops Isaac Sim within ~20 s: the supervisor (`scripts/run_isaac.py`)
  sends SIGTERM to Isaac Sim's process group, then SIGKILL. It does the same when the launch process itself dies
  (killed, crashed, closed terminal), so no Isaac Sim is left running in the background.

## Without ROS 2 launch

The same thing from any shell:

```bash
~/isaacsim/python.sh tools/spawn_sim.py \
    --world worlds/w3_foothills_morning/w3_foothills_morning.usda \
    --robot robots/warthog/warthog_ros.usda --x -40 --y -38.5 --yaw 45 [--headless] [--save composed.usd]
```

`--save` writes the composed stage (world + placed robot + clock graph) to a single file you can open in the GUI.

## Several robots

The launch file starts one Isaac Sim with one robot. For several robots in the same simulation, give each robot
USD its own namespace (`robot_ros2_setup.py --ns robot1`, `--ns robot2`, …) so their topics do not collide, and
reference the extra robots from a short script based on `tools/spawn_sim.py` (the placement code is the
`ground()` function and the block under `# robot`).
