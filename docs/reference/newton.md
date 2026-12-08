# PhysX or Newton?

Isaac Sim 6.2 ships two physics engines. **PhysX** is the default, and everything in this project is built and
validated on it. **Newton** is NVIDIA's GPU engine (Warp), with a MuJoCo Warp solver and an XPBD solver. In 6.2
it is the extension `isaacsim.physics.newton` (Newton 1.6). Can this project move to Newton, and should it?

**Verdict: stay on PhysX. Newton works, but it is not faster or better for this use.** Re-measure with each
Isaac Sim release; the comparison is one command (below).

## Measured

Same world (W2), same Jackal (the [tutorial](../tutorials/jackal.md) robot), same start (`s1`) and the same
command: 10 s at 1 m/s on all four wheels. RTX A4500, headless. The robot's ROS 2 graphs and sensors were off, so
this measures physics plus the base frame loop.

| | PhysX | Newton, MuJoCo Warp | Newton, XPBD |
|---|---:|---:|---:|
| Runs out of the box | yes | no (two fixes below) | no (two fixes below) |
| Load until the first step | **3 s** | 84 s | 84 s |
| Time per frame | **17.5 ms** | 47 ms (600 Hz or 120 Hz alike) | 47 ms |
| Rest height on terrain | 0.063 m | 0.063 m | 0.064 m |
| Distance driven (commanded 10 m) | 9.7 m | 7.9 m (damping 100) | 5.9 m |
| Stable with the tutorial's wheel drive (damping 10 000) | yes | **no**, NaN after 0.8 s | yes |
| Fell through terrain | no | no | no |

Both engines put the robot on the same triangle-mesh terrain at the same height, and neither tunnels.
They disagree on traction: Newton's contacts slip more. There is no ground truth here, so this says nothing
about which is *more accurate*; it does mean results from one engine do not transfer to the other without
re-tuning. In a large static world with one robot, Newton is about 2.7× slower per frame and much slower to start.
Its strength is thousands of small parallel environments (RL training), not this.

## The two fixes Newton needed (both now in the repository)

1. **An empty mesh in an asset.** NVIDIA's `Vegetation/Trees/Red_Cedar.usd` contains a mesh with no points.
   PhysX ignores it. Newton's USD importer fails ("zero-size array to reduction operation minimum"), and then
   *nothing* simulates. `tools/build_asset_lib.py` now deactivates empty meshes in its fix layer
   (`assets/lib/vegetation/_fix/`).
2. **Infinite wheel torque.** The URDF importer leaves each drive's Max Force at ∞. PhysX copes; every Newton
   solver explodes on the first wheel command. A finite limit (40 N·m for the Jackal, step 2 of the
   tutorial) fixes it and does not change PhysX's result (9.73 m either way).

## Can these robots be simulated, sensed and controlled on Newton?

| | On Newton in 6.2 |
|---|---|
| Robots imported from URDF | yes: the importer writes engine-neutral `UsdPhysics` plus a `Physics` variant (`physx` / `physics` / `mujoco`). The Jackal loads with each (7 bodies, 7 joints, 13 shapes) |
| RTX camera, RTX LiDAR | yes: they are rendered, so they don't depend on the physics engine |
| Odometry, TF, articulation controller graphs | built to follow the active engine (`isaacsim.core.nodes` 5.7.5+). **Not yet tested here with ROS 2 running** |
| Python control | `isaacsim.core.experimental.prims.Articulation` (velocity targets, poses) works on both engines, given `isaacsim.physics.newton.tensors` |
| Quadrupeds | Newton and MuJoCo Warp are where Isaac Lab trains legged policies. Running a trained policy in the engine it was trained in (sim-to-sim) is the one good future reason to use Newton here |

## Re-run the comparison

```bash
ISAAC=${ISAAC_SIM_PATH:-~/isaacsim}
R=robots/jackal/usd/jackal/jackal_ros.usda
$ISAAC/python.sh tools/physics_compare.py worlds/w2_woodland_dry --robot $R --engine physx --no-eggs
$ISAAC/python.sh tools/physics_compare.py worlds/w2_woodland_dry --robot $R --engine newton --solver mujoco \
    --damping 100 --no-eggs
```

Each prints one `RESULT {...}` line. Other options: `--solver xpbd`, `--hz`, `--substeps`, `--max-force`,
`--start sN`, `--flat` (plain ground plane), and `--off /World/<group>` to deactivate parts of a world when
bisecting a problem.

## Keeping the door open

Nothing in this repository depends on PhysX except the robots' selected `Physics` variant and
`spawn.launch.py` playing with the default engine. Worlds use plain `UsdPhysics` (triangle-mesh terrain, convex
hulls, capsules, `PhysicsMaterialAPI`), and both engines read them. If Newton becomes worthwhile, the switch is
one `SimulationManager.switch_physics_engine("newton")` in `tools/spawn_sim.py`, plus re-tuned wheel drives.
