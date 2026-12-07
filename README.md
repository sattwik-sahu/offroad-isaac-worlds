# Off-road worlds for Isaac Sim 6.2

Six procedurally generated, unstructured outdoor worlds for evaluating **autonomous off-road navigation** in
NVIDIA Isaac Sim 6.2, plus the tooling to put any wheeled robot in them and drive it over **ROS 2 Jazzy**.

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

* 120 m × 120 m of undulating terrain per world, with a **triangle-mesh collider** on the exact heightfield and
  per-surface friction (mud, gravel, rock, snow, ice …)
* research-based vegetation density and clustering; trees, rocks, logs and woody shrubs collide, grass and ferns
  do not (vehicles drive through them)
* **negative obstacles**: potholes and ditches carved into the ground
* loose debris as dynamic rigid bodies, ponds and puddles, verified spawn → goal routes, occupancy maps,
  ground-truth heightmaps
* validated by driving a Clearpath **Jackal** and **Warthog** into every obstacle class
* `ros2 launch offroad_sim_bringup spawn.launch.py world_usd:=… robot_usd:=… x:=… y:=… yaw:=…` brings up world +
  robot with camera, depth, LiDAR, IMU, odometry, TF and `cmd_vel`

## Quick start

```bash
# world (needs the asset packs, see the docs)
tools/build_world.sh configs/w2_woodland_dry.yaml --no-tour --no-bench

# ROS 2 Jazzy via pixi (IsaacSim-ros_workspaces), then this repo's package
cd ros2_ws && pixi run --manifest-path ~/IsaacSim-ros_workspaces/jazzy_ws/pixi.toml colcon build --symlink-install

# in a pixi shell:  unset LD_PRELOAD; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp; source install/setup.bash
ros2 launch offroad_sim_bringup spawn.launch.py \
    world_usd:=$PWD/../worlds/w2_woodland_dry/w2_woodland_dry.usda \
    robot_usd:=$PWD/../robots/jackal/jackal_ros.usda x:=-44 y:=-43 yaw:=45
ros2 run offroad_sim_bringup smoke_test
```

Full guides: [getting started](https://sattwik-sahu.github.io/offroad-isaac-worlds/getting-started/),
[Warthog tutorial](https://sattwik-sahu.github.io/offroad-isaac-worlds/tutorials/warthog/),
[collision model](https://sattwik-sahu.github.io/offroad-isaac-worlds/worlds/collisions/).

## Repository

| Path | |
|---|---|
| `configs/` | one YAML per world |
| `tools/` | world generator, asset pipeline, robot / ROS 2 tools, drive tests |
| `ros2_ws/src/offroad_sim_bringup` | ROS 2 package: spawn launch, robot description launch, smoke test |
| `robots/warthog/warthog.urdf.xacro` | Warthog entry point for the tutorial |
| `docs/`, `zensical.toml` | documentation site |
| `REPORT.md` | per-world statistics |

Generated worlds (~250 MB each), asset wrappers and robot USDs are not tracked; they are rebuilt from the
configs. The third-party asset packs (NVIDIA Vegetation pack, a Quixel Megascans kit, CC0 assets from Poly Haven
and ambientCG) keep their own licences and are not redistributed.

## License

Code and documentation: [Apache-2.0](LICENSE).
