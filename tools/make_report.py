"""Assemble REPORT.md from every world's config, nav/metadata.json and nav/bench.json.

Run: python3 tools/make_report.py
"""
import json
import os
import re

import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WORLDS = ["w1_subtropical_wet", "w2_woodland_dry", "w3_foothills_morning", "w4_forest_trail_fog", "w5_scrubland_windy", "w6_snow_conifer"]


def community(cfg_path):
    lines = open(cfg_path).read().splitlines()
    out, on = [], False
    for ln in lines:
        if ln.startswith("# Plant community"):
            on = True
        if on:
            if not ln.startswith("#"):
                break
            out.append(ln.lstrip("# ").strip())
    return " ".join(out).replace("Plant community: ", "")


rows, sections = [], []
for w in WORLDS:
    cfg_p = f"{ROOT}/configs/{w}.yaml"
    meta_p = f"{ROOT}/worlds/{w}/nav/metadata.json"
    if not (os.path.exists(cfg_p) and os.path.exists(meta_p)):
        continue
    cfg = yaml.safe_load(open(cfg_p))
    m = json.load(open(meta_p))
    b = json.load(open(f"{ROOT}/worlds/{w}/nav/bench.json")) if os.path.exists(f"{ROOT}/worlds/{w}/nav/bench.json") else {}
    c = m["counts"]
    t = m["terrain"]
    lt = cfg["lighting"]
    rs = cfg.get("render_settings", {})
    obs = c.get("obstacles", {})
    dyn = c.get("dynamic_bodies", {})
    gc = c.get("groundcover_instances", 0)
    size = m["size_m"]
    sk = cfg["terrain"].get("skirt", 40)
    rows.append(f"| {w[:2].upper()} | {cfg['title']} | {t['h_min']:.1f} … {t['h_max']:.1f} | {t['slope_p50']:.0f}° / "
                f"{t['slope_p95']:.0f}° | {c.get('trees_per_ha', 0):.0f} | {c.get('canopy_cover_pct', 0):.0f} % | "
                f"{sum(obs.values())} | {sum(dyn.values())} | {gc:,} | " +
                (f"{b['mean_fps']:.1f}" if b else "not run") + " |")
    routes = m["route_check"]
    s = [f"## {w[:2].upper()} — {cfg['title']}", "",
         f"**Plant community.** {community(cfg_p)}", "",
         f"**Dimensions.** {size:.0f} m × {size:.0f} m navigable area (0.25 m terrain grid, "
         f"{c.get('terrain_triangles', 0):,} triangles in {c.get('terrain_chunks', 64)} chunks). It is surrounded by a "
         f"{sk:.0f} m visual skirt plus a {cfg['terrain'].get('skirt_far', 0):.0f} m low-resolution horizon ring, and "
         f"invisible collision walls sit at ±{size/2:.0f} m.", "",
         f"**Terrain.** Height range {t['h_min']:.1f} to {t['h_max']:.1f} m. Slope: median {t['slope_p50']:.1f}°, "
         f"95th percentile {t['slope_p95']:.1f}°, max {t['slope_max']:.0f}°.",
         "Ground layers (share of area): " + ", ".join(f"{k} {100*v:.0f} %" for k, v in c.get("surface_fraction", {}).items())
         + f". Wetness is {cfg.get('wetness', 0)}.", "",
         "**Asset counts.**", "",
         "| Group | Count |", "|---|---|"]
    for k, v in obs.items():
        s.append(f"| Static {k} | {v} |")
    for k, v in dyn.items():
        s.append(f"| Dynamic {k} | {v} |")
    s.append(f"| Ground cover (PointInstancers, no physics) | {gc:,} |")
    s.append(f"| Decorative skirt trees (visual only) | {c.get('skirt_trees', 0)} |")
    s.append(f"| Unique obstacle prototypes | {len(c.get('obstacle_prototypes', []))} |")
    s.append(f"| Trees per ha / canopy cover | {c.get('trees_per_ha', 0)} / {c.get('canopy_cover_pct', 0)} % |")
    s += ["", "**Lighting.**",
          f"- HDRI sky: `{lt['hdri']}`, dome intensity {lt['dome_intensity']:.0f}.",
          f"- Sun: intensity {lt['sun_intensity']:.0f}, {lt.get('sun_kelvin', 5500)} K, angular size "
          f"{lt.get('sun_angle', 0.53)}°, elevation {lt['sun_elevation']}°, azimuth {lt['sun_azimuth']}°.",
          f"- RTX fog: start {rs.get('/rtx/fog/fogStartDist', '-')} m, end {rs.get('/rtx/fog/fogEndDist', '-')} m, "
          f"density {rs.get('/rtx/fog/fogDistanceDensity', '-')}."]
    if lt.get("cloud_shadows"):
        cs = lt["cloud_shadows"]
        s.append(f"- Moving cloud shadows: {int(100*cs['coverage'])} % coverage at {cs['wind_speed']} m/s, "
                 f"heading {cs['wind_dir_deg']}°. The loop repeats every {c.get('cloud_loop_seconds', '?')} s, and "
                 f"sun intensity flickers ±15 % while the timeline plays.")
    wt = m.get("water")
    if wt and wt["bodies"]:
        pd = [b for b in wt["bodies"] if b["kind"] == "pond"]
        ptxt = ", ".join(f"{b['area_m2']:.0f} m² / {b['max_depth']:.1f} m deep" for b in pd)
        s += ["", f"**Water.** {wt['ponds']} {'frozen ' if wt['frozen'] else ''}ponds ({ptxt}) and "
              f"{wt['puddles']} puddles; {wt['water_area_m2']:.0f} m² in total. "
              + ("Ice sheets collide, with ice friction (μ 0.10 / 0.07)." if wt["frozen"] else
                 "Open water has no collider; ponds are marked occupied in the nav map.")]
    s += ["", f"**Navigation.**",
          f"- Spawn: {m['spawn']['size_m']:.0f} m × {m['spawn']['size_m']:.0f} m pad at "
          f"({m['spawn']['xy'][0]:.0f}, {m['spawn']['xy'][1]:.0f}), yaw {m['spawn']['yaw_deg']:.0f}°.",
          f"- Goals: {len(routes)}, all verified reachable for a 0.4 m-radius robot.",
          f"- Route lengths: " + ", ".join(f"{r['path_len_m']:.0f} m" for r in routes)
          + f" (straight-line distance: " + ", ".join(f"{r['straight_m']:.0f}" for r in routes) + " m)."]
    if c.get("goals_moved"):
        s.append(f"- Goals moved off unreachable terrain: {c['goals_moved']}")
    st = m.get("settle")
    if st:
        s.append(f"- Dynamic bodies: {st['bodies']} pre-settled with PhysX (mean drop {st['mean_drop_m']:.2f} m, "
                 f"{len(st['removed'])} removed).")
    if b:
        s.append(f"- Performance (1280×720 RTX camera + OS1-128 RTX LiDAR + physics, RTX A4500, hidden viewport "
                 f"disabled): **{b['mean_fps']:.1f} FPS mean**, 5th-percentile {b['p5_fps']:.1f} FPS, p95 frame "
                 f"time {b['p95_ms']:.0f} ms.")
    s.append("")
    sections.append("\n".join(s))

hdr = """# Off-road worlds — report

Six worlds for autonomous off-road navigation in Isaac Sim 6.2. Units are 1 unit = 1 m, Z-up.
See `README.md` for how to load them and add robots.

| | World | Height (m) | Slope p50 / p95 | Trees/ha | Canopy | Static obstacles | Dynamic bodies | Ground cover | FPS* |
|---|---|---|---|---|---|---|---|---|---|
"""
foot = """
\\* Not yet re-measured after the water and density changes; run `tools/build_world.sh configs/<world>.yaml` without `--no-bench`. Measured with a 1280×720 RTX camera, an OS1-128 RTX LiDAR and physics running, flying along the routes for 60 s
on an RTX A4500. The hidden default viewport was disabled (see README).

## Collision setup (all worlds)
- **Terrain:** static triangle-mesh colliders, one per chunk, contact offset 0.02 m, rest offset 0. Each face gets
  the physics material of its dominant ground layer (mud, wet soil, soil, dry soil, sand, gravel, grass or rock).
- **Trees:** a static capsule around the trunk. Canopies and low branches are visual only.
- **Boulders, rocks over 0.6 m, outcrops:** static convex hulls; concave formations use convex decomposition.
- **Solid shrubs** (juniper, holly, yew, boxwood, acacia): a static shrunk convex hull.
- **Soft vegetation** (leafy shrubs, bamboo, tall grasses, ferns): no collision, so robots drive through.
- **Dynamic rigid bodies:** fallen logs (600 kg/m³), rocks under 0.6 m (2600 kg/m³), branches and small stones.
  All have convex-hull colliders, mass from volume × density, sleep thresholds set, and poses pre-settled with PhysX.
- **Not simulated:** stumps and root plates (static), and grass, litter and pebbles under 15 cm (PointInstancers).
- **Water:** open water is visual only, and faces under it use mud friction. W6 ice is a static triangle mesh with the ice material.
- **Physics scene:** TGS solver, GPU dynamics, CCD, 60 Hz. Friction combine mode is average.

## Known limitations
- Vegetation does not sway in the wind; the assets have no wind support.
- RTX LiDAR is not attenuated by fog.
- The asset library limits how exact the species can be, so some are stand-ins from the same genus or family:
  - Australian tree fern (*Cyathea*) stands in for *Alsophila*.
  - White pine stands in for limber pine.
  - Eastern red cedar stands in for Rocky Mountain juniper.
  - The *Acacia* asset is scaled up to represent sweet-thorn thickets.
"""
open(f"{ROOT}/REPORT.md", "w").write(hdr + "\n".join(rows) + "\n" + foot + "\n" + "\n".join(sections))
print("wrote REPORT.md with", len(rows), "worlds")
