# Getting started

Clone, install one pixi environment, download the assets, drive. Everything (ROS 2, assets, worlds, robots)
lives inside the repository folder. The only thing outside it is your Isaac Sim installation, which is never
modified.

## Requirements

| | Tested with |
|---|---|
| OS | Ubuntu 24.04, x86_64 |
| GPU | NVIDIA RTX A4500 (20 GB); any RTX GPU that runs Isaac Sim 6.2 |
| Isaac Sim | 6.2.0, standalone install (default location `~/isaacsim`) |
| [pixi](https://pixi.sh) | 0.40 or newer: `curl -fsSL https://pixi.sh/install.sh \| bash` |
| Disk | ~10 GB: 2.7 GB vegetation pack download plus the unpacked assets, ~1.5 GB for six worlds, ~2 GB for the pixi environment |

If Isaac Sim is not in `~/isaacsim`, tell the repository once per shell (or in your `~/.bashrc`):

```bash
export ISAAC_SIM_PATH=/opt/isaac-sim-6.2.0
```

## 1. Clone and install

```bash
git clone https://github.com/sattwik-sahu/offroad-isaac-worlds.git
cd offroad-isaac-worlds
pixi install          # ROS 2 Jazzy (RoboStack), colcon, rviz2, xacro, Clearpath descriptions, Python tools
pixi run build        # builds ros2_ws/ (the offroad_sim_bringup package)
```

The pixi environment lives in `.pixi/` inside the clone. Nothing is installed system-wide, and no ROS install is
needed. Isaac Sim keeps using its own bundled ROS 2 Jazzy libraries; both sides talk over FastDDS.

## 2. Download the assets

```bash
pixi run fetch-assets                    # vegetation pack + CC0 skies/textures + converted library
pixi run fetch-assets --with worlds      # optional: the six pre-built worlds (else build them, step 3)
pixi run fetch-assets --with robots      # optional: ready-made Jackal / Warthog (else follow the tutorial)
pixi run fetch-assets --list             # what is installed
```

Where each pack comes from is listed on [Asset packs](assets.md) and in `assets/sources.yaml`.

## 3. Build a world

Skip this step if you fetched `--with worlds`.

```bash
pixi run world w2                        # configs/w2_woodland_dry.yaml -> worlds/w2_woodland_dry/, ~3 min
```

It writes the USD layers, occupancy map, heightmap and [spawn/goal pairs](worlds/experiments.md).
Add `--previews` for still renders, or `--bench` for a 60 s FPS benchmark.

## 4. Drive a robot

You need a robot USD with sensors and ROS 2 graphs: `robots/jackal/usd/jackal/jackal_ros.usda`. Either fetch it
(`pixi run fetch-assets --with robots`), or build it in the Isaac Sim GUI in about 20 minutes with the
[Jackal tutorial](tutorials/jackal.md).

```bash
pixi run sim w2 jackal s1                # Isaac Sim opens: world W2, Jackal at spawn point s1
```

In a second terminal:

```bash
pixi shell                               # ROS 2 Jazzy + this repo sourced, FastDDS, same domain
ros2 topic list                          # /camera/rgb /camera/depth /lidar/points /odom /tf /cmd_vel /clock ...
pixi run teleop                          # drive with the keyboard
pixi run smoke                           # or: automated check of every sensor topic + cmd_vel
```

`pixi run sim <world> <robot> [sN] [launch args]` accepts every argument of the
[spawn launch file](ros2/launch.md), for example `headless:=true rviz:=true`.

## Commands at a glance

| Command | Does |
|---|---|
| `pixi run fetch-assets` | download asset packs into `assets/` |
| `pixi run world <w>` | generate a world from `configs/` |
| `pixi run experiments --all` | (re)write the spawn/goal pairs of every built world |
| `pixi run isaacsim` | the Isaac Sim GUI, ROS 2-ready (for the robot tutorials) |
| `pixi run description <robot>` | publish `robots/<robot>/<robot>.urdf.xacro` for *Import from ROS2 URDF Node* |
| `pixi run sim <w> <robot> [sN]` | world + robot in Isaac Sim, sensors and `cmd_vel` on ROS 2 |
| `pixi run teleop` / `pixi run smoke` | keyboard driving / automated sensor + drive check |
| `pixi shell` | a shell with ROS 2 and this repo sourced |
| `pixi run check` | check Isaac Sim, assets, worlds, robots and the ROS 2 build |

Next: [the worlds](worlds/index.md), [spawn/goal pairs](worlds/experiments.md), or the
[Jackal tutorial](tutorials/jackal.md).
