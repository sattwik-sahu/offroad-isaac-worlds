# Repository layout

```text
offroad-isaac-worlds/
  configs/                 one YAML per world (w1 … w6); configs/private/ is git-ignored overlays
  tools/                   generator, asset pipeline, robot / ROS 2 tools (see Tools)
  assets/
    materials/             terrain splat MDL and water MDL
    catalog/library.json   asset catalog (classes, sizes, collider types)
    lib/                   generated asset wrappers            (not in git: built from the asset packs)
    textures/              converted ground textures           (not in git)
  worlds/<w>/              generated worlds                     (not in git: ~250 MB each, rebuild with build_world.sh)
  robots/
    warthog/warthog.urdf.xacro   Warthog description entry point (tutorial)
    */usd, *_ros.usda            generated robot USDs           (not in git)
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
