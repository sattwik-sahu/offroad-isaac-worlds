# Troubleshooting

### Isaac Sim crashes (segfault in `omni.physx`) when the robot touches the ground

The terrain collider must not carry per-face physics materials as `GeomSubset`s — PhysX in Isaac Sim 6.2 crashes
when an articulation contacts such a mesh. Worlds generated with the current `generate_world.py` use one collision
mesh per material. Regenerate older worlds.

### `Expected RMW implementation identifier of 'rmw_fastrtps_cpp' but instead found 'rmw_zenoh_cpp'`

Something set `RMW_IMPLEMENTATION=rmw_zenoh_cpp` or pre-loads the Zenoh library (`LD_PRELOAD`), e.g. another ROS
workspace sourced in your shell profile. This repository's `pixi shell` uses FastDDS on both sides; start
from a clean terminal ([why](../ros2/pixi-setup.md)).

### `ROS2 Bridge startup failed` / `librcutils.so` not found

`ROS_DISTRO` was set when Isaac Sim started, so it skipped its bundled ROS 2 libraries. Start Isaac Sim with
`pixi run isaacsim` or `pixi run sim`, which unset it.

### No topics from Isaac Sim

* Same `ROS_DOMAIN_ID` in the launch terminal and the other terminals?
* `ros2 topic list` empty but `/clock` missing too → Isaac Sim is still starting (the first start compiles shaders
  for several minutes) or was started with a different RMW.
* Camera / LiDAR topics appear only after the first rendered frames; give it 10–20 s after `/clock`.

### The robot falls through the ground, has no physics, or lies in pieces

The URDF importer of Isaac Sim 6.x puts physics in a **`Physics` variant set** and selects `physx` only for the
session. Select it in the Property panel (▸ Variants ▸ Physics) before saving ([Jackal tutorial, step 2](../tutorials/jackal.md#2-three-settings-on-the-imported-robot)),
or use `robot_ros2_setup.py`, which selects it.

### The robot jumps or flies away on Play

It started inside the ground or inside an obstacle. Let `spawn.launch.py` compute `z` (omit `z:=`) and spawn on a
free spot — `/World/Nav/Spawn` is guaranteed obstacle-free; elsewhere check `nav/occupancy.png`.

### The robot brings its own PhysicsScene

Only the world's `/World/PhysicsScene` should exist. `spawn_sim.py` deactivates any `PhysicsScene` inside the robot.

### Isaac Sim keeps running after Ctrl+C on the launch

`python.sh` does not forward signals to Kit; `spawn.launch.py` runs it under `scripts/run_isaac.py`, which stops the
whole process group (SIGTERM, then SIGKILL after 20 s). If you start `spawn_sim.py` yourself in the background,
stop it with `kill -TERM -<pgid>`.

### `[PoseTree] target getObjectType eInvalid for '…/imu_link'` warnings

Harmless: the TF publisher falls back to the prim's transform for sensor prims.

### LiDAR missing, `OS1 … not found`

The RTX LiDAR configuration is referenced from NVIDIA's Isaac Sim asset server; the machine needs internet access
(or a local asset mirror set in Isaac Sim's settings). Use `--no-lidar` in `robot_ros2_setup.py` to go without.

### Camera images are mostly black / LiDAR returns all at one range

The LiDAR has been scaled up into a shell around the robot. Kit's *metrics assembler* rescales a referenced
sensor asset to the stage's `metersPerUnit`; a robot USD that declares `metersPerUnit = 0.01` but is modelled in
metres (e.g. `jackal_basic.usd`) makes the 8.7 cm Ouster OS1 an 8.7 m shell. `robot_ros2_setup.py` compares
the LiDAR with the chassis and resets such a scale (it logs `LiDAR was 8.70 wide on a 0.51 chassis …`). The
`smoke_test` fails on this case ("BLOCKED view").

### Slow simulation

An RTX camera plus an RTX LiDAR render every frame. Lower `--cam-res`, use `headless:=true`, or drop a sensor.
All rates are in simulated time; use `use_sim_time:=true` in your nodes.
