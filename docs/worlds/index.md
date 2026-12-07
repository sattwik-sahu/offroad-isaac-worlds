# The six worlds

Every world is **120 m × 120 m** of drivable terrain (1 unit = 1 m, Z-up, kg) surrounded by a visual-only skirt
and horizon ring, with invisible boundary walls at the edge. Vegetation follows a real plant community (the
config file of each world cites it); density, clustering and clearings come from Poisson-disk sampling over
noise-driven density masks, so there are no grids or uniform scatter.

| World | Trees (incl. saplings) | Rocks & boulders | Logs & stumps | Shrubs with collider | Loose debris (dynamic) | Relief (m) | Slope p95 (°) | Potholes / ditches | Ponds / puddles | Ground-cover instances |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| W1 subtropical, wet | 871 | 32 | 19 | 1506 | 159 | 4.2 | 11 | 5 / 2 | 3 / 18 | 11,667 |
| W2 open woodland, dry | 37 | 77 | 6 | 42 | 87 | 3.2 | 8 | 5 / 2 | 1 / 3 | 5,489 |
| W3 rocky foothills | 174 | 235 | 5 | 65 | 174 | 4.1 | 12 | 3 / 3 | 2 / 5 | 3,879 |
| W4 forest trail, fog | 856 | 31 | 34 | 634 | 192 | 4.0 | 11 | 5 / 2 | 2 / 20 | 8,836 |
| W5 rocky scrubland | – | 276 | 11 | 966 | 234 | 3.8 | 11 | 4 / 3 | 1 / 2 | 6,168 |
| W6 subalpine, snow | 807 | 80 | 20 | 125 | 138 | 4.8 | 12 | 3 / 1 | 3 / 10 (ice) | 63 |

Soft vegetation (grass clumps, ferns) adds further instances without colliders; W5 is treeless by design.

## W1 · Dense subtropical forest

East-Asian subtropical moist evergreen forest: broadleaf evergreen and windmill-palm canopy, tree ferns and wild
banana in moist ravines, a fern-dominated understory. Wet, overcast; mud and wet soil have low friction.

![W1 route view](../assets/media/w1_subtropical_wet_route0_35.jpg){ loading=lazy }
![W1 overview](../assets/media/w1_subtropical_wet_overview_ne.jpg){ loading=lazy width="49%" }
![W1 spawn](../assets/media/w1_subtropical_wet_spawn_elevated.jpg){ loading=lazy width="49%" }

## W2 · Open woodland

Midwestern oak savanna: oak groves, hawthorn and honey locust at grove edges, prairie bunchgrasses and granite
glacial erratics. Dry summer afternoon, hard sun.

![W2 route view](../assets/media/w2_woodland_dry_route0_35.jpg){ loading=lazy }
![W2 overview](../assets/media/w2_woodland_dry_overview_ne.jpg){ loading=lazy width="49%" }
![W2 spawn](../assets/media/w2_woodland_dry_spawn_elevated.jpg){ loading=lazy width="49%" }

## W3 · Rocky foothills

Rocky Mountain ponderosa pine – Douglas-fir woodland at historical (fire-maintained) density, junipers on rocky
outcrops, many rocks at every scale and narrow boulder passages. Clear morning, low sun.

![W3 route view](../assets/media/w3_foothills_morning_route0_35.jpg){ loading=lazy }
![W3 overview](../assets/media/w3_foothills_morning_overview_ne.jpg){ loading=lazy width="49%" }
![W3 spawn](../assets/media/w3_foothills_morning_spawn_elevated.jpg){ loading=lazy width="49%" }

## W4 · Forest trail

North-eastern hemlock – northern hardwood forest with a closed canopy, abundant coarse woody debris and exposed
roots. One winding narrow trail corridor (a density gap, not a road). Volumetric fog, 40–70 m visibility.

![W4 route view](../assets/media/w4_forest_trail_fog_route2_70.jpg){ loading=lazy }
![W4 overview](../assets/media/w4_forest_trail_fog_overview_ne.jpg){ loading=lazy width="49%" }
![W4 spawn](../assets/media/w4_forest_trail_fog_spawn_elevated.jpg){ loading=lazy width="49%" }

## W5 · Rocky scrubland

Karoo / Namaqualand rocky shrubland: dwarf shrubs in dense patches alternating with bare gravel, granite
boulders and outcrops. A cloud-shadow rig (time-sampled, loops with the timeline) moves shadows across the
ground while the simulation plays.

![W5 route view](../assets/media/w5_scrubland_windy_route0_35.jpg){ loading=lazy }
![W5 overview](../assets/media/w5_scrubland_windy_overview_ne.jpg){ loading=lazy width="49%" }
![W5 spawn](../assets/media/w5_scrubland_windy_spawn_elevated.jpg){ loading=lazy width="49%" }

## W6 · Snow conifer forest

Rocky Mountain subalpine spruce–fir forest in winter: snow cover, deadfall, stumps and boulders poking through,
frozen ponds with a static ice collider.

![W6 route view](../assets/media/w6_snow_conifer_route0_35.jpg){ loading=lazy }
![W6 overview](../assets/media/w6_snow_conifer_overview_ne.jpg){ loading=lazy width="49%" }
![W6 spawn](../assets/media/w6_snow_conifer_spawn_elevated.jpg){ loading=lazy width="49%" }

## What is inside a world folder

```text
worlds/<w>/
  <w>.usda             ROOT: open this one (defaultPrim /World, physics scene, render settings, sublayers)
  terrain.usdc         64 terrain chunks: render mesh + per-material collision meshes
  obstacles.usdc       trees, rocks, logs, shrubs (instanceable references with proxy colliders)
  debris_dynamic.usda  loose branches / stones / small logs: rigid bodies, pre-settled poses
  groundcover.usdc     grass, ferns, litter, pebbles: PointInstancers, no collision
  water.usda           pond / puddle surfaces (visual) or ice (collider) on W6
  physics.usda         PhysicsScene, physics materials, boundary walls
  lighting.usda        sun, HDRI dome, fog, cloud-shadow rig (W5)
  skirt.usdc           visual-only outer ring and horizon trees
  nav/                 metadata.json, occupancy.png/.yaml, heightmap.npy, topdown.png, drive_test.json
```

### Prim paths you will use

| Prim | What |
|---|---|
| `/World/PhysicsScene` | the only physics scene (TGS, GPU dynamics, CCD, 60 Hz) — robots must not bring their own |
| `/World/Nav/Spawn` | flattened, obstacle-free spawn pad; heading in its transform, size in `offroad:spawn_area_m` |
| `/World/Nav/Goal_0..5` | goals, each verified reachable from the spawn for a 0.4 m-radius robot |
| `/World/Terrain/Chunk_i_j` | terrain chunk (render) and `…/Collision_<material>` (collision) |
| `/World/Obstacles/<Trees\|Rocks\|Logs\|Shrubs\|WoodyShrubs\|SoftVegetation>` | positive obstacles |

### Navigation data (`nav/`)

| File | Content |
|---|---|
| `metadata.json` | spawn, goals, the 6 verified routes (x, y polylines), negative obstacles, terrain stats, counts |
| `occupancy.png` / `.yaml` | ROS `map_server` map, 0.5 m/cell; obstacles inflated by 0.4 m; steep slopes and negative obstacles occupied |
| `heightmap.npy` | ground-truth drivable height, float32, `H[j, i]` at `x = -60 + 0.25 i`, `y = -60 + 0.25 j` |
| `topdown.png` | hillshade with obstacles, routes, spawn and goals |
| `drive_test.json` | the physics validation results for this world ([Validation](../validation.md)) |

```python title="Read the spawn pose and the ground height in Python"
import json, numpy as np
meta = json.load(open("worlds/w3_foothills_morning/nav/metadata.json"))
H = np.load("worlds/w3_foothills_morning/nav/heightmap.npy")
x, y = meta["spawn"]["xy"]
i, j = int((x + 60) / 0.25), int((y + 60) / 0.25)
print("spawn", x, y, "yaw", meta["spawn"]["yaw_deg"], "ground z", H[j, i])
```
