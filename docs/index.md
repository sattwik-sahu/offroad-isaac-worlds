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

    `ros2 launch offroad_sim_bringup spawn.launch.py world_usd:=… robot_usd:=… x:=… y:=… yaw:=…` starts Isaac Sim,
    places the robot on the terrain and the robot's own OmniGraphs publish `/odom`, `/tf`, `/imu`, camera and LiDAR
    and subscribe to `/cmd_vel`.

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
    rsp -- "Import from ROS2 URDF Node" --> rusd[robot.usd]
    rusd --> setup[tools/robot_ros2_setup.py] --> rros[robot_ros.usda]
  end
  usd --> launch[ros2 launch offroad_sim_bringup spawn.launch.py]
  rros --> launch
  launch --> sim[Isaac Sim: world + robot playing]
  sim -- "/odom /tf /imu /camera/* /lidar/points /clock" --> stack[your navigation stack]
  stack -- "/cmd_vel" --> sim
```

Start with [Getting started](getting-started.md), or jump straight to the
[Warthog tutorial](tutorials/warthog.md).
