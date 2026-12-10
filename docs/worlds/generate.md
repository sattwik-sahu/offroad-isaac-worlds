# Generating a world

A world is fully described by one YAML file in `configs/`. The generator is deterministic for a given `seed`, so
the same config always produces the same world.

```bash
pixi run world w3                       # = tools/build_world.sh configs/w3_foothills_morning.yaml
```

`build_world.sh` runs the whole pipeline for one world:

```mermaid
flowchart LR
  A[generate_world.py<br/>terrain, water, negative obstacles,<br/>scatter, routes, USD layers, nav data] --> B[settle_dynamic.py<br/>3 s PhysX drop of loose debris,<br/>poses baked back]
  B --> C[make_views.py<br/>preview camera views]
  C -. --previews .-> D[render_views.py]
  C -. --bench .-> E[FPS bench: RTX camera + LiDAR]
```

The generator also writes `nav/experiments.yaml`, the [spawn/goal pairs](experiments.md).

| Flag | Effect |
|---|---|
| `--previews` | render the preview stills into `worlds/<w>/previews/` |
| `--bench` | 60 s FPS benchmark with an RTX camera and an RTX LiDAR |
| `--tour` | fly-through video (only if `tools/render_tour.py` is present; slow) |

### One file to share: `<w>.usdz`

The last build step packs the world into **one self-contained file**, `worlds/<w>/<w>.usdz` (0.5–1.1 GB). It holds
every layer, mesh, texture and MDL material the world uses, plus its `nav/` folder (occupancy map, heightmap,
spawn/goal pairs). Send that one file; it opens on any machine with Isaac Sim, without this repo or the asset
packs. Only Kit's built-in MDLs (`OmniPBR.mdl` …) come from Isaac Sim itself.

```bash
pixi run package w2                          # re-pack an already built world (pixi run world does it for you)
```

- **Open it**: *File ▸ Open* in Isaac Sim, or `open_stage(".../w2_woodland_dry.usdz")`. A packed world is
  read-only: add robots on top and *Save As* a new `.usda` if you want to keep your edits.
- **Launch it**: `ros2 launch offroad_sim_bringup spawn.launch.py world_usd:=/any/w2_woodland_dry.usdz robot:=jackal start:=s1`
  reads the spawn points and the heightmap straight from the package.
- **Same seed, same file**: generation is deterministic per config + seed, and the packer writes files in sorted
  order with fixed timestamps, so rebuilding a world gives a byte-identical `.usdz`.

## 1. Asset library

The generator places *wrappers* from `assets/lib/` — small USD files in metres that reference the source asset
(the visual, made instanceable) and add a collision proxy plus metadata (`offroad:cls`, height, footprint
radius, trunk radius, physics material). `pixi run fetch-assets` downloads them ready-made. To rebuild them
from the source packs in `assets/packs/`, see [Asset packs](../assets.md#rebuilding-the-library-from-source).

`tools/asset_registry.py` is the list of every asset with its class (`tree`, `boulder`, `log`, `shrub_solid`,
`shrub_woody`, `shrub_soft`, `groundcover`, ...), physics material and scale range. The class decides the
collider — see [Collision model](collisions.md).

## 2. Config reference

```yaml title="configs/w2_woodland_dry.yaml (abridged)"
name: w2_woodland_dry
seed: 2002
spawn: {xy: [-44.0, -43.0], size: 10.0, yaw_deg: 45.0}       # flattened obstacle-free pad
goals: [[43.0, 42.0], [51.0, -17.0], [-13.0, 50.0], ...]     # every goal must be reachable (A* check)

terrain:
  size: 120.0        # drivable square (m)
  res: 0.25          # grid (m); also the collision triangle size
  relief: 0.85       # global relief factor
  base:  {scale: 150.0, amp: 6.0}     # fBm octaves ...
  hills: {scale: 55.0,  amp: 2.2}
  mounds: {cell: 14.0, amp: 0.6, radius: 4.0, mask_scale: 60.0}
  erosion: {k: 0.0015, iters: 3, max_cut: 0.4, width_m: 1.2}

surfaces:            # 4 splat layers; each picks a texture and a PHYSICS material
  - {name: dry_soil,  tex: "ms:xbrgaba",          phys: dry_soil}
  - {name: dry_grass, tex: "ms:xbreagf",          phys: grass, rule: {noise: {...}, slope: [8, 16, -1]}}
  - {name: gravel,    tex: "ph:gravel_ground_01", phys: gravel, rule: {slope: [6, 11]}}

water: {ponds: 1, pond_radius: [6, 8], puddles: 3}
negative_obstacles: {potholes: 5, ditches: 2}                 # see "Negative obstacles"
dynamic: {logs: true, rock_max_m: 0.6}                         # loose debris as rigid bodies

layers:              # scatter layers, placed in order (trees first)
  - name: trees
    density_per_ha: 26
    species: {Black_Oak: 1.0, Scarlet_Oak: 0.5, Hawthorn: 0.45}
    clump: {scale: 38.0, lo: -0.05, hi: 0.45, power: 1.5}
lighting: {...}      # sun, HDRI dome, fog
```

| Key | Meaning |
|---|---|
| `seed` | changes everything random (terrain, scatter, routes) |
| `spawn`, `goals` | robot start pad and goal points; routes spawn → goal are planned and verified |
| `terrain.*` | noise octaves, mounds, hydraulic + thermal erosion; `relief` scales all heights |
| `surfaces[].phys` | physics material of that ground layer: `mud`, `wet_soil`, `soil`, `dry_soil`, `sand`, `gravel`, `grass`, `rock`, `snow`, `ice` |
| `water` | ponds and puddles carved into the terrain (`frozen: true` makes ice) |
| `negative_obstacles` | dry potholes and ditches, see [Negative obstacles](negative-obstacles.md) |
| `layers[]` | scatter layers: density per hectare, species weights, clumping, slope limits, route clearance |

### Physics materials

| Material | Static μ | Dynamic μ | Restitution |
|---|---:|---:|---:|
| mud | 0.45 | 0.35 | 0.0 |
| wet_soil | 0.60 | 0.50 | 0.0 |
| soil | 0.65 | 0.55 | 0.0 |
| dry_soil | 0.70 | 0.60 | 0.0 |
| sand | 0.55 | 0.45 | 0.0 |
| gravel | 0.65 | 0.55 | 0.05 |
| grass | 0.55 | 0.45 | 0.0 |
| rock | 0.80 | 0.70 | 0.1 |
| wood (logs, trunks) | 0.60 | 0.50 | 0.1 |
| snow (packed) | 0.35 | 0.28 | 0.0 |
| ice | 0.10 | 0.07 | 0.05 |

(Combine mode *average*; all in `tools/generate_world.py`, `PHYS_MATERIALS`.)

## 3. Easter eggs

Each world config ends with an optional `easter_eggs:` block: animated characters and animals placed beside
the main route. Turn them on or off per world:

```yaml title="configs/w6_snow_conifer.yaml (end)"
easter_eggs:
  enabled: true        # false: build the world without them
  items:
    - {kind: penguins_moose, route_frac: 0.6, offset: 10.0, ice_age: true, herd_frac: 0.18}
```

then rebuild the world (`pixi run world w6`). The models come from the optional characters pack
(`pixi run fetch-assets --with characters`). If the pack is missing, the world is built without them and the
generator prints a note.

| Key | Meaning |
|---|---|
| `enabled` | build the characters into `easter_eggs.usdc` (sublayer of the world) |
| `items[].kind` | which group: `alligators` (W1), `madagascar_trio` (W2), `kong` (W3), `dinosaurs` (W4), `delorean` (W5), `penguins_moose` (W6) |
| `route_frac`, `offset` | where along the main route (0–1) and how far to its side (m) |
| other keys | per-kind options, documented at the top of `tools/easter_eggs.py` |

The characters are animated on a 20 s loop that plays with the timeline. Cameras and the RTX LiDAR see them.
They have no colliders, except the **animals that move through the scene**: the W6 moose and the W4
spinosaurus. Those carry kinematic box proxies that follow the animation and stop or push a robot. The spawn
launch has `no_eggs:=true` to switch the whole layer off for a run without rebuilding.
