# Pixi + ROS 2 Jazzy

No system ROS install is needed. The repository's own `pixi.toml` provides ROS 2 Jazzy from
[RoboStack](https://robostack.github.io/), plus colcon, rviz2, xacro, `robot_state_publisher`,
`teleop_twist_keyboard`, Nav2's map server, the Clearpath robot descriptions and the Python tools. The
environment lives in `.pixi/` inside the clone.

```bash
pixi install            # once, ~2 GB
pixi run build          # colcon build of ros2_ws/ (offroad_sim_bringup)
```

## Every terminal

```bash
pixi shell              # ROS 2 + ros2_ws sourced, RMW_IMPLEMENTATION=rmw_fastrtps_cpp, ROS_DOMAIN_ID=0
```

or run a single command with `pixi run <task>` / `pixi run ros2 topic list`. The activation is in
`tools/env/activate.sh`. It sets `OFFROAD_ROOT`, a default `ISAAC_SIM_PATH` (`~/isaacsim`) and `ROS_DOMAIN_ID`,
and sources `ros2_ws/install` once it is built.

## Isaac Sim and pixi side by side

Isaac Sim 6.2 brings its **own** ROS 2 Jazzy libraries (FastDDS and CycloneDDS, not Zenoh). It must not load
pixi's libraries, so every way this repository starts Isaac Sim removes the pixi paths from its environment:

| Command | Starts |
|---|---|
| `pixi run sim <world> <robot> [sN]` | world + robot through `spawn.launch.py` |
| `pixi run isaacsim` | the plain Isaac Sim GUI (`$ISAAC_SIM_PATH/isaac-sim.sh`), for the [robot tutorials](../tutorials/jackal.md) |

Both keep `AMENT_PREFIX_PATH` pointing at the pixi environment. It is only a search path, used by
*File ▸ Import from ROS2 URDF Node* to find `package://` meshes, and loads no libraries. Both also use the same
`RMW_IMPLEMENTATION` (FastDDS) and `ROS_DOMAIN_ID` as `pixi shell`, so `ros2 topic list` in a pixi shell sees
Isaac Sim's topics.

!!! warning "Do not export `ROS_DISTRO` for Isaac Sim"
    If `ROS_DISTRO` is set when Isaac Sim starts, it assumes a system ROS is sourced and does not load its
    bundled libraries ("Could not load the dynamic library from librcutils.so … ROS2 Bridge startup failed").
    `pixi run isaacsim` unsets it for you.

## Different machines or several users

* `ROS_DOMAIN_ID`: set it before `pixi shell` / `pixi run sim` (e.g. `export ROS_DOMAIN_ID=17`) so lab
  machines on one network do not hear each other.
* `ISAAC_SIM_PATH`: the Isaac Sim install root, if it is not `~/isaacsim`.

## Check

```bash
pixi run check
```

```text
Isaac Sim
  ok    /home/you/isaacsim
ROS 2 (pixi)
  ok    ros2 (jazzy, rmw_fastrtps_cpp)
  ok    ros2_ws built
Assets
  installed  vegetation  required  https://d4i3qtqj3r0z5.cloudfront.net/Vegetation_NVD@10012.zip
  ...
```

Next: [spawn a world and a robot](launch.md).
