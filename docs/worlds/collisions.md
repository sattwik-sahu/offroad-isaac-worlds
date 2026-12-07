# Collision model

The worlds are built for evaluating **navigation**, so the rule for colliders is: *whatever would stop or
seriously deflect a real off-road vehicle collides; whatever a vehicle drives through or over does not.*
Colliders are simplified proxies (capsules, convex hulls) authored with `purpose = guide`, so they are never
rendered and never seen by RTX cameras or LiDAR — sensors see the full-detail visual meshes.

## What collides and why

| Element | Collider | Why |
|---|---|---|
| **Ground** (all 64 terrain chunks) | static **triangle mesh** (`approximation = none`), the exact 0.25 m heightfield, one mesh per physics material | the vehicle must ride the real undulation, not a flat plane; per-material meshes give mud, gravel, rock, snow ... their own friction |
| **Negative obstacles** (potholes, ditches) | part of the ground mesh | they are holes *in* the ground |
| **Pond / puddle beds** | part of the ground mesh | a robot entering water drives on the bed |
| Liquid water surfaces | none | water is visual; the bed underneath is the ground |
| **Ice** (frozen ponds, W6) | static collider at the ice surface, `ice` material (μ ≈ 0.1) | ice carries the vehicle |
| **Tree trunks** | capsule fitted to the trunk: radius from the bark points near the base, height up to the first fork (max 3.5 m) | trunks stop vehicles |
| Tree canopy / foliage | none | branches and leaves above the vehicle do not stop it; a trunk-only proxy keeps PhysX cheap |
| **Rocks, boulders, outcrops** | convex hull, or convex decomposition for concave formations | rocks stop vehicles; decomposition keeps narrow passages open |
| **Logs, stumps, root plates** | convex hull / decomposition | logs block or must be climbed |
| **Solid shrubs** (juniper, boxwood, yew, holly, cedar shrub, acacia ...) | convex hull of the bush | dense woody bushes are effectively solid |
| **Woody shrubs** (barberry, privet, hibiscus, viburnum, agave, hydrangea, elder ...) | octagonal prism around the **stem core** (radius 0.4 × crown, 0.12–0.9 m; height 0.7 × bush, 0.35–1.5 m) | the woody base stops a vehicle; the leafy outer crown is pushed through |
| **Loose debris** (branches, sticks, stones < 0.6 m, small logs) | **dynamic** rigid bodies, convex hull, mass from volume × density | vehicles push them around; poses are pre-settled so nothing jumps at t = 0 |
| Soft vegetation (grass clumps, pampas / fountain grass, crane lily, ferns) | none | a vehicle drives through them |
| Ground cover (grass, ferns, leaf litter, pebbles < 0.3 m, flat ground-scan slabs) | none | traversable; tens of thousands of instances with no physics cost |
| **Boundary** | four invisible box walls at the map edge | keeps robots on the map |
| Skirt / horizon trees | none (deactivated physics) | outside the drivable area |
| Animated obstacles (optional private layer) | kinematic boxes riding on the animated transform | see below |

!!! info "Why soft vegetation has no collider"
    PhysX colliders are rigid: a collider on a grass clump would stop the robot dead like a rock. Real vehicles
    flatten grass. Leaving it out keeps the dynamics right; your perception stack still *sees* it (it is in the
    RTX render and LiDAR), which is exactly the traversability-estimation problem off-road navigation is about.

## How the ground collider is built

```text
/World/Terrain/Chunk_3_4                 Mesh  (render: splat material, normals, UVs)
/World/Terrain/Chunk_3_4/Collision_soil  Mesh  purpose=guide, CollisionAPI, MeshCollisionAPI(approximation=none),
                                               material:binding:physics -> /World/PhysicsMaterials/soil
/World/Terrain/Chunk_3_4/Collision_rock  Mesh  ... -> /World/PhysicsMaterials/rock
```

Each terrain face is assigned the physics material of the dominant surface layer at that face (and `mud` under
open water). Faces with the same material form one collision mesh.

!!! warning "Isaac Sim 6.2: no per-face material subsets on colliders"
    An earlier version bound materials with `GeomSubset`s (`physicsMaterial` family) on a single collision mesh.
    PhysX in Isaac Sim 6.2 **crashes** (native segfault inside `omni.physx`) as soon as an articulated robot touches
    such a mesh. One mesh per material avoids it and is what the generator writes now.

## Animated obstacles

Skinned (animated) meshes cannot collide in PhysX. If a world contains animated characters (an optional,
private layer — none ship with this repository), each one gets a few box colliders fitted to its rest pose,
parented under the animated transform, with `RigidBodyAPI(kinematicEnabled = true)`. PhysX moves kinematic
bodies with the time-sampled animation every step; vehicles cannot push them, and they push vehicles.
`tools/collision_proxies.py` is the generic helper:

```python
from collision_proxies import add_proxy
add_proxy(stage, "/World/Movers/Deer_1", "/World/Movers/Deer_1/Model", rest_points, length_axis=1, up_axis=2, n_seg=4)
```

## Checking it yourself

The [validation](../validation.md) drive tests run a wheeled robot into each class in every world and record the
contacts. To inspect colliders in the GUI: *Viewport ▸ Show By Type ▸ Physics ▸ Colliders ▸ All*.
