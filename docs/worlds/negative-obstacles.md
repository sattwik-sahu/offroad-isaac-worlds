# Negative obstacles

A *negative obstacle* is a hazard **below** the surrounding ground: a pothole, a washout, a ditch. They are
carved into the terrain heightfield exactly like the water bodies — the same terrain mesh, the same static
triangle-mesh collider — just without water in them. A robot that only looks for things sticking up will drive
straight into them; a perception stack has to notice the missing or low depth / LiDAR returns.

![Jackal driving into a ditch (W4, brightened for display)](../assets/media/jackal_w4_pothole.gif){ loading=lazy }

## Shapes

| Kind | Footprint | Depth | Placement |
|---|---|---|---|
| `pothole` | round, radius 0.6–1.4 m | 0.35–0.8 m | 0–4 m off a spawn→goal route |
| `ditch` | stadium (capsule), 4–9 m long × 0.8–1.6 m wide | 0.4–1.0 m | **across** a route (route tangent + 90° ± 25°), forcing a detour |

The outline is wobbled with noise so it looks natural; walls are steep (about 60–70° on the 0.25 m grid) with a
slightly rounded floor. The rim height is the median of the ground just outside the hole, so the cut is flat
across, not tilted.

Placement rules: not within the spawn pad (+10 m), not within 8 m of a goal, not on slopes above 12°, not within
4 m of water, and at least `spacing` metres between two negative obstacles. Scatter (trees, rocks, shrubs,
ground cover) is kept out of the hole and its rim.

## Config

```yaml title="configs/&lt;world&gt;.yaml"
negative_obstacles:
  potholes: 5                  # round holes with steep walls
  pothole_radius: [0.6, 1.4]
  pothole_depth: [0.35, 0.8]
  ditches: 2                   # trenches laid across a route
  ditch_length: [4.0, 9.0]
  ditch_width: [0.8, 1.6]
  ditch_depth: [0.4, 1.0]
  route_offset: [0.0, 4.0]     # distance of the centre from a route (m)
  spacing: 10.0                # min distance between two negative obstacles (m)
```

Remove the block (or set the counts to 0) to generate a world without them.

## Ground truth

Every negative obstacle is listed in `nav/metadata.json` (here: W6):

```json
"negative_obstacles": [
  {"kind": "ditch", "xy": [-15.72, -17.46], "yaw_deg": 119.1, "size_m": [5.99, 1.13],
   "depth_m": 0.75, "rim_z": -0.239, "floor_z": -0.991},
  {"kind": "pothole", "xy": [11.43, -31.29], "yaw_deg": 203.5, "size_m": [2.03, 2.03],
   "depth_m": 0.65, "rim_z": 0.359, "floor_z": -0.293}
]
```

Their footprints are marked **occupied** in `nav/occupancy.png`, and `nav/heightmap.npy` contains the carved
ground, so you can score a run (did the robot enter a hole?) without touching the simulator.

```python title="Did a trajectory enter a negative obstacle?"
import json, numpy as np
meta = json.load(open("worlds/w4_forest_trail_fog/nav/metadata.json"))
def in_hole(x, y):
    for o in meta["negative_obstacles"]:
        dx, dy = x - o["xy"][0], y - o["xy"][1]
        a = np.radians(o["yaw_deg"]); u = dx * np.cos(a) + dy * np.sin(a); v = -dx * np.sin(a) + dy * np.cos(a)
        L, W = o["size_m"]; hl = max(L / 2 - W / 2, 0)
        if np.hypot(max(abs(u) - hl, 0), v) < W / 2:
            return o
    return None
```
