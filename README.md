# Off-road worlds for Isaac Sim 6.2

Six procedurally generated, unstructured outdoor worlds for testing **autonomous off-road navigation** in NVIDIA
Isaac Sim 6.2. Any wheeled robot can be put in them and driven over **ROS 2 Jazzy**. The repository is
self-contained: one `pixi install` gives you ROS 2, and every path stays inside the clone.

**Documentation:** https://sattwik-sahu.github.io/offroad-isaac-worlds/

![W4 forest trail](docs/assets/media/w4_forest_trail_fog_route0_35.jpg)

| World | Plant community | Conditions |
|---|---|---|
| W1 | East-Asian subtropical moist forest | wet, overcast |
| W2 | Midwestern oak savanna / open woodland | dry summer afternoon |
| W3 | Rocky Mountain ponderosa pine – Douglas-fir foothills | clear morning, low sun |
| W4 | North-eastern hemlock – northern hardwood forest trail | volumetric fog |
| W5 | Karoo / Namaqualand rocky shrubland | moving cloud shadows |
| W6 | Subalpine spruce–fir forest in winter | snow, frozen ponds |

## Quick start

```bash
git clone https://github.com/sattwik-sahu/offroad-isaac-worlds.git && cd offroad-isaac-worlds
pixi install                       # ROS 2 Jazzy + tools, inside .pixi/
pixi run build                     # ROS 2 package
pixi run fetch-assets              # asset packs -> assets/   (add --with worlds robots to skip building them)
pixi run world w2                  # build a world (~3 min)
pixi run sim w2 jackal s1          # Isaac Sim: world W2, Jackal at spawn point s1
# second terminal
pixi run teleop                    # drive; or: pixi shell, then ros2 topic list / rviz2
```

Isaac Sim 6.2 is the only thing outside the repository. Set `ISAAC_SIM_PATH` if it is not in `~/isaacsim`.

## What is in a world

* 120 m × 120 m of undulating terrain with a **triangle-mesh collider** on the exact heightfield, and friction
  per surface (mud, gravel, rock, snow, ice …).
* Research-based vegetation density and clustering. Trees, rocks, logs and woody shrubs collide; grass and ferns
  don't, so vehicles drive through them.
* **Negative obstacles**: dry potholes and ditches carved into the ground.
* Loose debris as dynamic rigid bodies, plus ponds, puddles and frozen tarns.
* `nav/experiments.yaml`: **spawn/goal pairs `s1/g1 … s8/g8`**, each checked reachable, for repeatable
  experiments.
* Occupancy maps, ground-truth heightmaps, and a top-down overview.
* Validated by driving a Clearpath **Jackal** and **Warthog** into every obstacle class.
* Optional animated easter eggs, switched on or off with `easter_eggs.enabled` in each world config.

## Robots

The [Jackal tutorial](https://sattwik-sahu.github.io/offroad-isaac-worlds/tutorials/jackal/) builds a robot entirely
in the Isaac Sim GUI. It imports the robot from its ROS 2 description, adds a front RGB-D camera and an Ouster
LiDAR, then adds the ROS 2 graphs for the camera, LiDAR, odometry (`world → odom → base_link`) and `cmd_vel`.
The same steps work for the Husky, the Warthog and other open-source rovers.

## Repository

| Path | |
|---|---|
| `pixi.toml` | the environment and every command (`pixi task list`) |
| `configs/` | one YAML per world (terrain, vegetation, lighting, easter eggs) |
| `tools/` | world generator, asset pipeline, experiments, robot and ROS 2 helpers, drive tests |
| `ros2_ws/src/offroad_sim_bringup` | ROS 2 package: spawn launch, robot description launch, smoke test |
| `robots/<name>/` | robot descriptions (xacro) and, once built or fetched, their USDs |
| `assets/sources.yaml` | where each asset pack is downloaded from |
| `docs/`, `zensical.toml` | documentation site |

Generated worlds, the asset packs and robot USDs are not tracked: `pixi run fetch-assets` downloads them. The
third-party asset packs (NVIDIA Vegetation pack, a Megascans kit, CC0 assets from Poly Haven) keep their own
licences.

## License

Code and documentation: [Apache-2.0](LICENSE).
