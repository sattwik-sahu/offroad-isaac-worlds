# Pixi + ROS 2 Jazzy setup

No system ROS install is needed. ROS 2 Jazzy comes from [RoboStack](https://robostack.github.io/) through
[pixi](https://pixi.sh), using NVIDIA's
[IsaacSim-ros_workspaces](https://github.com/isaac-sim/IsaacSim-ros_workspaces) `jazzy_ws` (it already contains
`ros-jazzy-clearpath-common`, `robot_state_publisher`, `xacro`, `rviz2`, Nav2 and `teleop_twist_keyboard`).

## 1. Create the workspace

Isaac Sim ships a skill script that clones the repository and builds `jazzy_ws` with pixi:

```bash
bash ~/isaacsim/skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh \
    --method pixi --distro jazzy --repo-path ~/IsaacSim-ros_workspaces
```

On Ubuntu 24.04 pixi is an explicit opt-in (`--method pixi`); the script runs `pixi install` and then
`pixi run build` (colcon). It takes ~10 minutes and ~6 GB the first time. When it ends with
`Pixi build complete` the environment is ready.

## 2. Build this repository's ROS 2 package with that environment

```bash
cd offroad-isaac-worlds/ros2_ws
pixi run --manifest-path ~/IsaacSim-ros_workspaces/jazzy_ws/pixi.toml colcon build --symlink-install
```

## 3. Every new terminal

```bash
pixi shell --manifest-path ~/IsaacSim-ros_workspaces/jazzy_ws/pixi.toml
unset LD_PRELOAD                                   # the env pre-loads the Zenoh RMW; we use FastDDS
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0                             # same value on every terminal and for Isaac Sim
source ~/offroad-isaac-worlds/ros2_ws/install/setup.bash
```

!!! warning "Why FastDDS and not the workspace's default Zenoh"
    `jazzy_ws/pixi.toml` activates `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and pre-loads `librmw_zenoh_cpp.so`.
    Isaac Sim 6.2 runs with its **bundled** ROS 2 Jazzy libraries (the launch file strips the pixi environment
    from Isaac Sim's process, like NVIDIA's `isaacsim_bringup` does), and those include FastDDS and CycloneDDS but
    **not Zenoh**. Both sides must use the same middleware, so use FastDDS everywhere. Without
    `unset LD_PRELOAD` every ROS process fails with
    `Expected RMW implementation identifier of 'rmw_fastrtps_cpp' but instead found 'rmw_zenoh_cpp'`.

For one-off commands you can skip the interactive shell:

```bash
pixi run --manifest-path ~/IsaacSim-ros_workspaces/jazzy_ws/pixi.toml bash -c '
  unset LD_PRELOAD; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  source ~/offroad-isaac-worlds/ros2_ws/install/setup.bash
  ros2 topic list'
```

## 4. Check

```bash
ros2 pkg list | grep -E "offroad_sim_bringup|clearpath_platform_description"
# offroad_sim_bringup
# clearpath_platform_description
```

Next: [spawn a world and a robot](launch.md).
