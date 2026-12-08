# Off-road Isaac Worlds

Six procedurally generated, unstructured outdoor worlds for evaluating **off-road navigation** in
[Isaac Sim 6.2](https://docs.isaacsim.omniverse.nvidia.com/), plus a ROS 2 Jazzy bring-up that drops any wheeled
robot USD into any world with one launch command.

![W4 forest trail in fog](assets/media/w4_forest_trail_fog_route0_35.jpg){ loading=lazy }

<div class="grid cards" markdown>

-   **Undulating, collidable ground**

    Every world is a 120 m × 120 m heightfield on a 0.25 m grid, triangulated into a static PhysX triangle-mesh
    collider with per-surface friction (mud, soil, gravel, rock, snow ...). Robots follow the relief.

-   **Positive and negative obstacles**

    Tree trunks, boulders, logs and woody shrubs block; grass, ferns and leaf litter do not. Dry potholes and
    ditches are carved into the terrain near the routes — *negative obstacles* a planner must perceive.

-   **ROS 2 Jazzy via pixi**

    `pixi run sim w2 jackal s1` starts Isaac Sim with world W2 and the Jackal at spawn point `s1`. The robot's
    own OmniGraphs publish `/odom`, `world → odom → base_link`, camera and LiDAR, and subscribe to `/cmd_vel`.
    Each world comes with reachable [spawn/goal pairs](worlds/experiments.md) for repeatable experiments.

-   **Validated with real robots**

    A Clearpath Jackal and a Clearpath Warthog (imported with *Import from ROS2 URDF Node*) were driven into every
    obstacle class in every world. Results are on the [Validation](validation.md) page.

</div>

## The worlds at a glance

| | World | Ground | Weather / light |
|---|---|---|---|
| W1 | [Dense subtropical forest](worlds/index.md#w1-dense-subtropical-forest) | mud, wet soil, leaf litter, 3 ponds | wet, overcast |
| W2 | [Open oak woodland](worlds/index.md#w2-open-woodland) | dry soil, dry grass, gravel | dry summer afternoon |
| W3 | [Rocky foothills](worlds/index.md#w3-rocky-foothills) | rock, gravel, compact soil | clear morning, low sun |
| W4 | [Mixed forest trail](worlds/index.md#w4-forest-trail) | soil, roots, mud, 20 puddles | fog, low light |
| W5 | [Rocky scrubland](worlds/index.md#w5-rocky-scrubland) | sand, gravel, rock | moving cloud shadows |
| W6 | [Subalpine conifer forest](worlds/index.md#w6-snow-conifer-forest) | snow, frozen ponds (ice) | winter |

## How the pieces fit

```mermaid
flowchart LR
  subgraph World["World (Isaac Sim USD)"]
    cfg[configs/w*.yaml] --> gen[tools/generate_world.py] --> usd[worlds/&lt;w&gt;/&lt;w&gt;.usda]
  end
  subgraph Robot["Robot (USD with ROS 2 graphs)"]
    xacro[URDF / xacro] --> rsp[robot_state_publisher]
    rsp -- "Import from ROS2 URDF Node" --> rusd[robot.usda]
    rusd -- "GUI: sensors + ROS 2 OmniGraphs" --> rros[robot_ros.usda]
  end
  usd --> launch[pixi run sim world robot sN]
  rros --> launch
  launch --> sim[Isaac Sim: world + robot playing]
  sim -- "/odom /tf /camera/* /lidar/points /clock" --> stack[your navigation stack]
  stack -- "/cmd_vel" --> sim
```

Start with [Getting started](getting-started.md), then build a robot with the
[Jackal tutorial](tutorials/jackal.md).
