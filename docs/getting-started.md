# Getting started

## Requirements

| | Tested with |
|---|---|
| OS | Ubuntu 24.04 x86_64 |
| GPU | NVIDIA RTX A4500 (20 GB). Any RTX GPU that runs Isaac Sim 6.2 |
| Isaac Sim | 6.2.0 (standalone install at `~/isaacsim`) |
| ROS 2 | Jazzy through **pixi** (RoboStack), using [IsaacSim-ros_workspaces](https://github.com/isaac-sim/IsaacSim-ros_workspaces) |
| Disk | ~1.5 GB for six generated worlds; ~0.5 GB for the converted asset library |

!!! note "Asset packs are not in this repository"
    The worlds are built from third-party vegetation, rock and ground-texture packs (the NVIDIA *Vegetation*
    pack that ships with Omniverse, a Quixel Megascans quarry kit, and CC0 assets from Poly Haven and
    ambientCG). They keep their own licences and are not redistributed here. Put them under one folder and point
    `OFFROAD_ASSET_ROOT` at it (default: `../../Assets` relative to the repository). See
    [Generating a world](worlds/generate.md#1-asset-library).

## Clone

```bash
git clone https://github.com/sattwik-sahu/offroad-isaac-worlds.git
cd offroad-isaac-worlds
```

## Two helper commands you will see everywhere

=== "USD without Kit (fast)"

    The generator only needs `pxr` + numpy. Isaac Sim's bundled Python has both; `tools/usd_env.sh` sets the
    paths and defines a `kpy` shell function:

    ```bash
    source tools/usd_env.sh
    kpy tools/generate_world.py configs/w2_woodland_dry.yaml
    ```

=== "Isaac Sim (physics, rendering, ROS 2)"

    Anything that steps physics, renders or talks ROS 2 runs inside Isaac Sim:

    ```bash
    ~/isaacsim/python.sh tools/spawn_sim.py --world worlds/w2_woodland_dry/w2_woodland_dry.usda \
        --robot robots/jackal/jackal_ros.usda
    ```

## Quick start (world + robot + ROS 2 in 5 commands)

```bash
# 1. build a world (generate + settle debris + nav data), ~2-4 min
tools/build_world.sh configs/w2_woodland_dry.yaml --no-tour --no-bench

# 2. ROS 2 Jazzy workspace with pixi (once) - see "Pixi + Jazzy setup"
bash ~/isaacsim/skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh --method pixi --distro jazzy

# 3. build this repo's ROS 2 package with that environment
cd ros2_ws && pixi run --manifest-path ~/IsaacSim-ros_workspaces/jazzy_ws/pixi.toml colcon build --symlink-install

# 4. spawn world + robot (in a pixi shell, FastDDS)
pixi shell --manifest-path ~/IsaacSim-ros_workspaces/jazzy_ws/pixi.toml
unset LD_PRELOAD; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source install/setup.bash
ros2 launch offroad_sim_bringup spawn.launch.py \
    world_usd:=$PWD/../worlds/w2_woodland_dry/w2_woodland_dry.usda \
    robot_usd:=$PWD/../robots/jackal/jackal_ros.usda x:=-44 y:=-43 yaw:=45

# 5. in a second pixi shell (same three env lines): drive it
ros2 run offroad_sim_bringup smoke_test
```

Next: read about [the worlds](worlds/index.md) or follow the [Warthog tutorial](tutorials/warthog.md).
