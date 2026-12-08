# Repository layout

```text
offroad-isaac-worlds/
  pixi.toml, pixi.lock     the environment (ROS 2 Jazzy, tools) and every command: `pixi task list`
  configs/                 one YAML per world (w1 … w6)
  tools/                   generator, asset pipeline, robot / ROS 2 tools (see Tools)
  assets/
    materials/             terrain splat MDL and water MDL
    catalog/library.json   asset catalog (classes, sizes, collider types)
    sources.yaml           where each asset pack is downloaded from (pixi run fetch-assets)
    packs/                 the source packs: Vegetation/, External_CC0/, megascans/, animals/   (not in git)
    lib/                   generated asset wrappers            (not in git: built from the asset packs)
    textures/              converted ground textures           (not in git)
  worlds/<w>/              generated worlds (not in git: ~250 MB each; pixi run world <w>)
    nav/experiments.yaml   spawn/goal pairs s1/g1 … s8/g8
  robots/<name>/
    <name>.urdf.xacro      description entry point (pixi run description <name>)
    usd/<name>/            imported robot + <name>_ros.usda with sensors and ROS 2 graphs   (not in git)
  ros2_ws/src/offroad_sim_bringup/   ROS 2 (ament_python) package: launch files, smoke test, Isaac Sim supervisor
  docs/                    this site (zensical)
  zensical.toml            site configuration
  REPORT.md                per-world numbers (counts, terrain statistics, lighting, FPS)
```

## Building this site

```bash
python3 -m venv .venv && .venv/bin/pip install zensical
.venv/bin/zensical serve            # http://localhost:8000, live reload
.venv/bin/zensical build --clean    # static site in site/
```

The site is deployed to GitHub Pages by `.github/workflows/docs.yml` on every push to `main`.
Screenshots and GIFs are regenerated with `tools/make_docs_media.sh` (needs the worlds and Isaac Sim).
