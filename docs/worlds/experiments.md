# Spawn / goal pairs for experiments

Every world ships `nav/experiments.yaml`: eight spawn points `s1 … s8` and eight goals `g1 … g8`, with every
`sN → gN` pair checked to be reachable. Use them to run the same navigation trials in every world.

```bash
pixi run sim w4 jackal s3        # Jackal at s3, facing along its path; drive it to g3
```

<div class="grid" markdown>

![W4 pairs](../assets/media/experiments_w4.jpg)
![W2 pairs](../assets/media/experiments_w2.jpg)

</div>

<small>W4 (left) and W2: spawns are green, goals are yellow, and the blue lines are the reference shortest paths. Dark red is occupied
(trees, rocks, logs, ponds, negative obstacles and slopes too steep to drive).</small>

## The file

```yaml title="worlds/w4_forest_trail_fog/nav/experiments.yaml (excerpt)"
world: w4_forest_trail_fog
robot_radius_m: 0.9
points:
  s1: {x: -44.0, y: -40.0, z: 0.688, yaw_deg: 45.0}
  g1: {x: 27.5, y: 29.0, z: -0.991}
  s2: {x: 54.0, y: -52.5, z: 0.149, yaw_deg: 106.7}
  g2: {x: 7.5, y: -28.5, z: -1.464}
  ...
pairs:
- {spawn: s1, goal: g1, path_m: 123.6, straight_m: 116.0, tortuosity: 1.07, max_slope_deg: 16.7, min_clearance_m: 1.11}
- {spawn: s2, goal: g2, path_m: 78.3, straight_m: 61.9, tortuosity: 1.26, max_slope_deg: 9.3, min_clearance_m: 1.11}
  ...
path_m:                       # shortest path length for every spawn -> goal combination
  s1: {g1: 123.6, g2: 70.5, ...}
```

| Field | Meaning |
|---|---|
| `points.sN` | spawn: world-frame position (m), ground height `z`, and `yaw_deg` facing along the first 5 m of the path |
| `points.gN` | goal position and ground height |
| `pairs[].path_m` | length of the reference shortest path (m) |
| `pairs[].straight_m`, `tortuosity` | straight-line distance, and path / straight ratio (how much the route winds) |
| `pairs[].max_slope_deg` | steepest ground the reference path crosses |
| `pairs[].min_clearance_m` | closest the reference path comes to an obstacle edge |
| `path_m` | the same path length for all 64 combinations: any `si → gj` is reachable as well |

The reference paths (x, y every ~1 m) are in `nav/experiments_paths.json`, and the overview image is
`nav/experiments.png`.

Coordinates are in the world frame, the frame of `nav/occupancy.yaml` too. When the robot is launched with
`spawn.launch.py`, TF `world` is this frame (the launch pins `world → odom` to the spawn pose). So a goal from
the file can be sent straight to a planner in frame `world`.

## How the points are chosen

`tools/experiments.py` works on any built world. It needs only `nav/occupancy.png`, `nav/heightmap.npy` and
`nav/metadata.json`, so it runs in seconds:

1. **Inflate** the occupancy map (already inflated by 0.4 m) to the robot radius, 0.9 m by default. That covers a
   Warthog; a smaller robot simply has more room.
2. Keep only the **largest connected free region**. Every point inside it can reach every other point.
3. **Candidate points** are at least 1.5 m from any obstacle, on ground flatter than 8° across the footprint,
   4 m inside the boundary walls, and away from animated animals and characters.
4. `s1` is the world's spawn pad. The other spawns are spread over the map by farthest-point sampling.
5. For each spawn, run Dijkstra (cost rises with slope and near obstacles) and pick a goal **45–120 m** of path away, as
   far as possible from the points already chosen.

Regenerate with other settings:

```bash
pixi run experiments worlds/w3_foothills_morning --pairs 12 --robot-radius 0.5 --min-path 30
pixi run experiments --all                      # every built world
```

`pixi run world <name>` writes the file automatically. To change the defaults for a world, add an
`experiments:` block to its config, for example `experiments: {pairs: 12, robot_radius: 0.5}`.

!!! note "What reachable means here"
    Reachable means a collision-free path exists in the 2D occupancy map for a robot of `robot_radius_m`, on ground
    no steeper than the world's limit (22–28°). Soft vegetation (grass, ferns) is not an obstacle: the robot drives
    through it. Whether a given robot can actually climb the `max_slope_deg` of a pair depends on its traction.
    The Jackal and the Warthog managed every slope in the [validation](../validation.md) runs.
