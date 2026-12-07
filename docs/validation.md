# Validation

`tools/drive_test.py` drives a real wheeled robot through each world with PhysX and checks that the ground and
the obstacles behave as an off-road vehicle expects. Every world was tested with the **Clearpath Jackal**
(0.5 m, 17 kg) and W3 additionally with the **Clearpath Warthog** (1.5 m, 590 kg).

```bash
~/isaacsim/python.sh tools/drive_test.py worlds/w4_forest_trail_fog \
    --robot /path/to/jackal_basic.usd [--only terrain,tree,pothole] [--frames out/]
```

Results are merged into `worlds/<w>/nav/drive_test.json`.

## Scenarios

| Scenario | Target | Pass when |
|---|---|---|
| `terrain` | the straight, obstacle-free 20 m stretch of a verified route with the **most relief** | the robot covers > 80 % of it, its height above ground varies < 0.1 m, and its pitch follows the terrain slope (median error < 3°) |
| `tree` | a tree trunk ≥ 0.6 m tall with a clear approach | contacts with the trunk, and the robot does not pass through it |
| `woody` | a woody shrub core | contacts, and no pass-through |
| `rock` | a rock / boulder ≥ 0.6 m | contacts, and no pass-through |
| `log` | a log or stump | contacts, and the robot is stopped **or climbs over** (a valid outcome for a log) |
| `soft` | soft vegetation (grass clump, fern) | the robot drives through it (no collider by design) |
| `pothole` | the narrowest ditch / pothole with a clear approach | the chassis drops > 0.15 m below its ride height, i.e. the robot falls in |
| `animal` | an animated obstacle with a kinematic collision proxy | contacts (the robot is stopped or pushed) |

The robot is steered toward the target (P-control on heading) at 1.2 m/s; targets are picked automatically so
that the approach corridor is free of other colliders and the ground before the target is smooth.

## Jackal results

| World | terrain (pitch err) | tree | woody | rock | log | soft | pothole (chassis below rim) |
|---|---|---|---|---|---|---|---|
| W1 subtropical | ✅ 0.68° | ✅ stopped | ✅ stopped | ✅ stopped | ✅ climbed | – | ✅ 0.73 m |
| W2 woodland | ✅ 0.54° | ✅ stopped | ✅ stopped | ✅ stopped | ✅ climbed | ✅ drove through | ✅ 0.30 m |
| W3 foothills | ✅ 0.75° | ✅ stopped | – | ✅ stopped | ✅ climbed | ✅ drove through | ✅ 0.60 m |
| W4 forest trail | ✅ 0.74° | ✅ stopped | ✅ stopped | ✅ stopped | ✅ stopped | – | ✅ 0.25 m |
| W5 scrubland | ✅ 0.52° | – | ✅ stopped | ✅ stopped | ✅ stopped | – | ✅ 0.72 m |
| W6 snow | ✅ 0.58° | ✅ stopped | – | ✅ stopped | ✅ stopped | – | ✅ 0.46 m |

"–" = the world has no instance of that class with a clear, smooth approach (e.g. W5 has no trees).
For the Jackal the pothole column gives how far the chassis' lowest point ended below the rim of the ditch; the
current pass criterion (drop below the robot's own ride height > 0.15 m) was added later for the larger Warthog;
the W4 Jackal re-run under it dropped 0.56 m (pass).

The animated-obstacle check passed in every world that has the optional animal layer (50–690 contacts per run;
the robot is stopped or shoved aside by the moving proxy).

**Terrain following.** Over the 20 m stretches the ground rose and fell by 0.9–1.5 m and the terrain pitch
changed by 12–34°; the chassis pitch tracked it with a median error of 0.5–0.75°.

<div class="grid" markdown>

![Jackal W4 terrain](assets/media/jackal_w4_terrain.gif){ loading=lazy }
![Jackal W4 tree](assets/media/jackal_w4_tree.gif){ loading=lazy }
![Jackal W2 woody](assets/media/jackal_w2_woody.gif){ loading=lazy }
![Jackal W2 rock](assets/media/jackal_w2_rock.gif){ loading=lazy }

</div>

<small>Chase-camera recordings of the drive tests. W4 is a fog-bound closed-canopy forest; its clips are brightened
for display.</small>

## Warthog results (W3)

| terrain | tree | rock | log | pothole |
|---|---|---|---|---|
| ✅ 0.86° | ✅ stopped | ✅ stopped | ✅ climbed (0.58 m log) | ✅ drop 0.25 m into a 0.9 m ditch |

The Warthog's 0.6 m wheels bridge narrow ditches partially; the chassis still drops 0.25 m, so the hazard is
real for it too.

<div class="grid" markdown>

![Warthog W3 terrain](assets/media/warthog_w3_terrain.gif){ loading=lazy }
![Warthog W3 rock](assets/media/warthog_w3_rock.gif){ loading=lazy }
![Warthog W3 pothole](assets/media/warthog_w3_pothole.gif){ loading=lazy }
![Warthog W6 tree](assets/media/warthog_w6_tree.gif){ loading=lazy }

</div>

## ROS 2 end to end

See [Smoke test](ros2/smoke-test.md): both robots publish every sensor and follow `cmd_vel` through the
`spawn.launch.py` flow (Jackal in W2, Warthog in W6).
