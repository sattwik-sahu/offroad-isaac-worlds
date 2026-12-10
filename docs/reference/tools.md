# Tools

Everything lives in `tools/`. The common commands are pixi tasks (`pixi task list`):

| Task | Runs |
|---|---|
| `pixi run world <w>` | `build_world.sh` (generate → settle → views → one-file `<w>.usdz`) |
| `pixi run package <w>` | `package_world.py`: re-pack a built world into one self-contained `.usdz` |
| `pixi run experiments <world dir>` | `experiments.py`: spawn/goal pairs |
| `pixi run fetch-assets [--with …]` / `pack-assets` | `fetch_assets.py` / `pack_assets.py` |
| `pixi run isaacsim` | Isaac Sim GUI, ROS 2-ready (`isaacsim.sh`) |
| `pixi run description <robot>` | `robot_state_publisher` for `robots/<robot>/<robot>.urdf.xacro` |
| `pixi run sim <world> <robot> [sN]` | `spawn.launch.py` (`sim.sh`) |
| `pixi run teleop`, `pixi run smoke` | keyboard drive, smoke test |
| `pixi run check` | `check_setup.sh`: what is installed, what is missing |

**kpy** = USD-only Python (`source tools/usd_env.sh`, no Kit, fast);
**isaac** = `$ISAAC_SIM_PATH/python.sh` (Kit: physics, rendering, ROS 2).

## World pipeline

| Tool | Runs with | What it does |
|---|---|---|
| `build_world.sh <config>` | bash | full pipeline for one world: generate → settle → views → package (→ previews, FPS bench) |
| `package_world.py <world dir>` | kpy | packs the world + `nav/` into one deterministic, self-contained `<w>.usdz` |
| `generate_world.py <config>` | kpy | terrain, water, negative obstacles, scatter, routes; writes all USD layers and `nav/` |
| `terrain.py`, `noise.py` | (module) | heightfield synthesis: fBm, ridged noise, domain warp, mounds, hydraulic + thermal erosion |
| `water.py` | (module) | ponds and puddles: site selection, carving, waterline surfaces, ice |
| `negative_obstacles.py` | (module) | dry potholes and ditches carved into the terrain |
| `settle_dynamic.py <world dir>` | isaac | 3 s PhysX drop of the loose debris, bakes rest poses into `debris_dynamic.usda` |
| `make_views.py <world dir>` | kpy | preview / benchmark camera views from `nav/metadata.json` |
| `render_views.py --stage … --views …` | isaac | headless RTX stills; `--bench-seconds N --lidar --play` = FPS benchmark |
| `restyle_water.py` | kpy | re-author water / ice materials of generated worlds without regenerating |
| `make_report.py` | kpy | regenerate `REPORT.md` from configs and `nav/` data |
| `experiments.py <world dir> / --all` | python | reachable spawn/goal pairs → `nav/experiments.yaml` ([details](../worlds/experiments.md)) |
| `easter_eggs.py`, `char_rig.py` | (module) | optional animated characters (`easter_eggs:` in a config) |

## Asset library

| Tool | Runs with | What it does |
|---|---|---|
| `asset_registry.py` | (module) | every prototype: source, class, physics material, scale range |
| `catalog_vegetation.py` | kpy | catalog the source packs: units, bounds, triangle counts |
| `convert_fbx.py` | isaac | Megascans FBX → USD |
| `fetch_cc0.py` | kpy | download the curated CC0 set (Poly Haven, ambientCG) |
| `normalize_assets.py` | kpy | metres, Z-up, base pivot |
| `decimate_assets.py` | isaac | triangle budgets per class (Scene Optimizer) |
| `build_asset_lib.py` | kpy | `assets/lib/*.usda` wrappers + collision proxies, `assets/catalog/library.json` |
| `collision_proxies.py` | (module) | kinematic box proxies for animated (skinned) obstacles |
| `paths.py` | (module) | where the asset packs live (`assets/packs`, or `$OFFROAD_PACKS`) |
| `fetch_assets.py`, `pack_assets.py` | python | download / zip the packs listed in `assets/sources.yaml` ([Asset packs](../assets.md)) |

## Robots and ROS 2

| Tool | Runs with | What it does |
|---|---|---|
| `import_urdf_from_ros.py --out-dir …` | isaac | scripted *File ▸ Import from ROS2 URDF Node* |
| `robot_ros2_setup.py in.usd out.usda` | isaac | add sensors + ROS 2 OmniGraphs to a wheeled robot ([details](../ros2/robot-setup.md)) |
| `spawn_sim.py --world … --robot …` | isaac | open a world, place the robot on the terrain, publish `/clock`, play (used by `spawn.launch.py`) |
| `drive_test.py <world dir> --robot …` | isaac | physics validation drives ([Validation](../validation.md)) |
| `deploy_robot_example.py` | isaac | minimal Python example: load a world and drop robots at the spawn |
| `physics_compare.py <world dir> --robot … --engine physx\|newton` | isaac | same drive on PhysX and Newton ([PhysX or Newton?](newton.md)) |
| `docs/gui_jackal.py` | isaac (GUI) | replays the [Jackal tutorial](../tutorials/jackal.md) in the GUI and screenshots each step |
| `make_docs_media.sh`, `docs_media.py` | bash / python3 | regenerate the screenshots and GIFs of this site |

## ROS 2 package `offroad_sim_bringup`

| Entry | What it does |
|---|---|
| `spawn.launch.py` | world + robot + pose → running simulation ([Spawn launch file](../ros2/launch.md)) |
| `robot_description.launch.py robot:=<name>` (or `xacro_file:=…`) | `robot_state_publisher` for a xacro / URDF (input for the URDF-from-ROS 2 import) |
| `config/offroad.rviz` | RViz: TF, LiDAR, odometry, camera (`rviz:=true`) |
| `smoke_test` | end-to-end check: `/clock`, sensor rates, `cmd_vel` → `odom` ([Smoke test](../ros2/smoke-test.md)) |
| `scripts/run_isaac.py` | supervisor that makes Ctrl+C on the launch stop Isaac Sim reliably |
