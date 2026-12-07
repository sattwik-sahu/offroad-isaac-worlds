# Tutorial: a Clearpath Warthog in any world

This walks through the complete flow with the **Clearpath Warthog** (W200), from its ROS 2 description to a robot
driving through a generated world with camera, depth, LiDAR, IMU and odometry over ROS 2:

```mermaid
flowchart LR
  A[warthog.urdf.xacro<br/>clearpath_platform_description] -->|robot_state_publisher| B[Isaac Sim<br/>Import from ROS2 URDF Node]
  B -->|export| C[warthog.usda]
  C -->|robot_ros2_setup.py| D[warthog_ros.usda<br/>+ ROS 2 graphs & sensors]
  E[configs/w6_snow_conifer.yaml] -->|build_world.sh| F[w6_snow_conifer.usda]
  D --> G[spawn.launch.py<br/>world + robot + pose]
  F --> G
  G --> H[/odom /tf /imu /camera/* /lidar/points ← /cmd_vel/]
```

Prerequisites: Isaac Sim 6.2 at `~/isaacsim`, the [pixi Jazzy workspace](../ros2/pixi-setup.md) (it contains
`clearpath_platform_description`), and this repository's `ros2_ws` built. Every *pixi terminal* below means:

```bash
pixi shell --manifest-path ~/IsaacSim-ros_workspaces/jazzy_ws/pixi.toml
unset LD_PRELOAD; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0
source ~/offroad-isaac-worlds/ros2_ws/install/setup.bash
```

## 1. Publish the robot description

The Warthog description lives in `clearpath_platform_description` as macros; `robots/warthog/warthog.urdf.xacro`
instantiates the platform:

```xml title="robots/warthog/warthog.urdf.xacro"
<?xml version="1.0"?>
<robot name="warthog" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:include filename="$(find clearpath_platform_description)/urdf/common.urdf.xacro"/>
  <xacro:include filename="$(find clearpath_platform_description)/urdf/w200/w200.urdf.xacro"/>
  <xacro:w200 color="yellow"/>
</robot>
```

Start `robot_state_publisher` with it (*pixi terminal 1*, leave it running):

```bash
ros2 launch offroad_sim_bringup robot_description.launch.py \
    xacro_file:=$HOME/offroad-isaac-worlds/robots/warthog/warthog.urdf.xacro
```

```bash
# check (pixi terminal 2)
ros2 param get /robot_state_publisher robot_description | head -3
```

## 2. Import it into Isaac Sim and export to USD

=== "GUI: File ▸ Import from ROS2 URDF Node"

    Isaac Sim reads `package://` meshes through the ament index, so start it with the pixi environment's prefix
    on `AMENT_PREFIX_PATH` and the same RMW / domain:

    ```bash
    export AMENT_PREFIX_PATH=$HOME/IsaacSim-ros_workspaces/jazzy_ws/.pixi/envs/default
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0
    ~/isaacsim/isaac-sim.sh          # a normal (non-pixi) terminal
    ```

    1. **Window ▸ Extensions**: make sure `isaacsim.ros2.urdf` is enabled.
    2. **File ▸ Import from ROS2 URDF Node**.
    3. **ROS 2 Node**: `robot_state_publisher`, click **Find Node**. The status shows that the description was found.
    4. **USD Output**: select `robots/warthog/usd`.
    5. **Colliders**: Collision Type **Convex Hull**. **Options**: Base Type **Mobile** (the Warthog has no fixed base).
    6. **Import**. The importer writes `robots/warthog/usd/warthog/warthog.usda` (plus its payload layers). That
       *is* the exported USD, so there's no extra *Save As*.

    The dialog has no joint-drive settings. Step 3 below gives the wheel joints velocity drives
    (stiffness 0, damping 10⁴).

=== "Script (same importer, headless)"

    `tools/import_urdf_from_ros.py` is the scripted twin of that menu: same `RobotDefinitionReader`, same
    `URDFImporter`, same settings.

    ```bash
    AMENT_PREFIX_PATH=$HOME/IsaacSim-ros_workspaces/jazzy_ws/.pixi/envs/default \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0 \
    ~/isaacsim/python.sh tools/import_urdf_from_ros.py --out-dir robots/warthog/usd
    ```

    ```text
    [import] waiting for robot_description from /robot_state_publisher ...
    [import] got the description (packages resolved): ...
    [import] wrote robots/warthog/usd/warthog/warthog.usda
    ```

You can stop `robot_state_publisher` now.

!!! warning "Select the physics variant"
    Isaac Sim 6.2's importer stores the physics (rigid bodies, joints, colliders) in a **`Physics` variant set**
    with *no default selection*. Opened as is, the robot has no physics. `robot_ros2_setup.py` (step 3) selects `physx` for you; if you
    use the raw import elsewhere, select it in the Property panel (*Variants ▸ Physics ▸ physx*).

## 3. Add the ROS 2 interface

```bash
~/isaacsim/python.sh tools/robot_ros2_setup.py robots/warthog/usd/warthog/warthog.usda \
    robots/warthog/warthog_ros.usda --max-speed 4.0
```

This finds the four wheel joints, computes the wheel radius (0.305 m) and track (1.136 m), mounts an IMU, a
640×480 RGB-D camera and an Ouster OS1-32 RTX LiDAR on the chassis, and saves action graphs for `cmd_vel`,
`odom`, `tf`, `joint_states`, `imu`, `camera/*` and `lidar/points` into `warthog_ros.usda`
([details](../ros2/robot-setup.md)). The original import is only referenced, never modified.

## 4. Generate a world and save it

```bash
tools/build_world.sh configs/w6_snow_conifer.yaml --no-tour --no-bench
cp -r worlds/w6_snow_conifer /data/sim/        # optional: the folder is self-contained
```

The world file to use is `worlds/w6_snow_conifer/w6_snow_conifer.usda`. Its spawn pad is at (-42, -42),
heading 45°.

## 5. Launch world + robot

*pixi terminal 1:*

```bash
ros2 launch offroad_sim_bringup spawn.launch.py \
    world_usd:=$HOME/offroad-isaac-worlds/worlds/w6_snow_conifer/w6_snow_conifer.usda \
    robot_usd:=$HOME/offroad-isaac-worlds/robots/warthog/warthog_ros.usda \
    x:=-42.0 y:=-42.0 yaw:=45.0 rviz:=true
```

```text
[spawn] world …/w6_snow_conifer.usda
[spawn] robot …/warthog_ros.usda -> /World/Robot at x=-42.00 y=-42.00 z=0.37 yaw=45.0 deg
[spawn] robot OmniGraphs: ['/World/Robot/ROS2']
[spawn] publishing /clock
[spawn] playing (Ctrl+C or close the window to stop)
```

## 6. Drive it

*pixi terminal 2:*

```bash
ros2 topic list
ros2 run offroad_sim_bringup smoke_test --ros-args -p linear:=1.5     # automated check
ros2 run teleop_twist_keyboard teleop_twist_keyboard                  # or drive by hand
```

```text
odometry moved 4.57 m in 3.4 s of sim time (commanded 1.50 m/s -> 1.34 m/s achieved)
PASS
```

(1.34 of 1.5 m/s: acceleration phase and wheel slip on packed snow, μ = 0.35.)

![Warthog W6](../assets/media/warthog_w6_terrain.gif){ loading=lazy width="49%" }
![Warthog W6 tree](../assets/media/warthog_w6_tree.gif){ loading=lazy width="49%" }

The same `warthog_ros.usda` works unchanged in every world — swap `world_usd` and the pose. Driving tests of the
Warthog against trees, rocks, logs and ditches are on the [Validation](../validation.md) page.

## Other robots

Any wheeled robot with a ROS 2 description works the same way: publish it with `robot_description.launch.py`,
import, run `robot_ros2_setup.py` (it adapts to 2 or 4 wheels, skid-steer or differential), launch. For a robot
already available as USD (e.g. the Jackal from Isaac Sim's asset library), start at step 3:

```bash
~/isaacsim/python.sh tools/robot_ros2_setup.py /path/to/jackal_basic.usd robots/jackal/jackal_ros.usda \
    --disable-existing-graphs
```
