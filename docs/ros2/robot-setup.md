# Scripted robot setup (optional)

The launch file only spawns USDs; whatever ROS 2 interface a robot has must be **inside its USD** as OmniGraph
action graphs. `tools/robot_ros2_setup.py` adds a complete, standard interface to any wheeled robot USD (for
example the one exported by *Import from ROS2 URDF Node*), without modifying the original file:

```bash
~/isaacsim/python.sh tools/robot_ros2_setup.py robots/warthog/usd/warthog/warthog.usda \
    robots/warthog/warthog_ros.usda --max-speed 4.0
```

```text
[ros2-setup] selected the 'physx' variant of the importer's Physics variant set
[ros2-setup] articulation /warthog/Geometry/base_link/chassis_link, chassis /warthog/Geometry/base_link/chassis_link
[ros2-setup] left wheels ['front_left_wheel_joint', 'rear_left_wheel_joint'], right wheels ['front_right_wheel_joint', 'rear_right_wheel_joint']
[ros2-setup] wheel radius 0.305 m, track 1.136 m
[ros2-setup] IMU /warthog/Geometry/base_link/chassis_link/imu_link
[ros2-setup] camera /warthog/Geometry/base_link/chassis_link/camera_link at x=0.71 z=0.56
[ros2-setup] LiDAR /warthog/Geometry/base_link/chassis_link/lidar_link (OS1:OS1_REV6_32ch10hz1024res) at z=0.63
[ros2-setup] saved robots/warthog/warthog_ros.usda
```

## What gets added

The output is a small layer that **references** the input and adds, under the robot's root prim:

| Interface | Topic (relative, so `--ns` prefixes it) | Type | Rate (sim) |
|---|---|---|---|
| velocity command → differential drive → wheel velocity targets | `cmd_vel` (sub) | `geometry_msgs/Twist` | — |
| odometry (ground-truth chassis pose and twist) | `odom` | `nav_msgs/Odometry` | 60 Hz |
| TF: `odom → <chassis>`, `<chassis> → links, imu_link, camera_link, lidar_link` | `tf` | `tf2_msgs/TFMessage` | 60 Hz |
| joint states | `joint_states` | `sensor_msgs/JointState` | 60 Hz |
| IMU on the chassis | `imu` | `sensor_msgs/Imu` | 60 Hz |
| RGB camera, 640×480, looking forward | `camera/rgb` | `sensor_msgs/Image` | ~60 Hz |
| depth from the same camera | `camera/depth` | `sensor_msgs/Image` (32FC1, m) | ~60 Hz |
| camera intrinsics | `camera/camera_info` | `sensor_msgs/CameraInfo` | ~60 Hz |
| RTX LiDAR (Ouster OS1, 32 ch, 10 Hz) on top | `lidar/points` | `sensor_msgs/PointCloud2` | 10 Hz |

`/clock` is published by the launch (one per simulation), not by the robot.

```text
/warthog                       (references the imported robot, Physics variant = physx)
  Geometry/base_link/chassis_link
    imu_link                   IsaacImuSensor
    camera_link                Camera (focal 18 mm, square pixels)
    lidar_link                 OS1 RTX LiDAR
  ROS2                         OmniGraph (execution), ticks on play
    Tick, Context, SimTime
    CmdVel → Lin/Ang → Diff → Wheels0, Wheels1  (IsaacArticulationController per left/right pair)
    Odom → PubOdom, PubOdomTF
    PubTF, PubJoints, ReadImu → PubImu
    CamRP → CamRGB, CamDepth, CamInfo
    LidarRP → LidarPC
```

## How it finds things

* **Articulation / chassis:** the prim with `ArticulationRootAPI`; the chassis is the rigid body called
  `base_link` or `chassis_link`, else the parent of the wheel joints.
* **Wheels:** revolute joints whose child link name contains `wheel`, split into left/right by name (or by the
  sign of their lateral offset), front first.
* **Wheel radius / track:** from the wheel link's bounding box and the wheels' lateral spacing; override with
  `--wheel-radius` / `--track`.
* **Drives:** wheel joints get velocity drives (stiffness 0; damping kept if set, else 10⁴).
* **Isaac Sim 6.x importers** put physics in a `Physics` variant set (`physx` / `mujoco` / `none`) with no default
  selection — the wrapper selects `physx`, otherwise the robot would have no rigid bodies.

## Options

| Option | Default | |
|---|---|---|
| `--ns` | *(none)* | ROS 2 namespace for every topic |
| `--wheel-radius`, `--track` | auto | differential-drive geometry |
| `--max-speed` | 2.0 | m/s limit in the differential controller |
| `--wheel-damping`, `--wheel-max-force` | keep | wheel drive gains |
| `--cam-res` | `640x480` | camera resolution |
| `--lidar-config` | `OS1:OS1_REV6_32ch10hz1024res` | RTX LiDAR `config[:variant]` (`Example_Rotary`, `OS0`, `OS2`, `VLS_128`, `XT32_SD10`, …) |
| `--no-camera`, `--no-lidar`, `--no-imu` | | leave a sensor out |
| `--disable-existing-graphs` | | deactivate OmniGraphs the robot already has (e.g. a stock `cmd_vel` graph) |

!!! note "LiDAR assets are fetched from NVIDIA's asset server"
    The OS1 LiDAR prim references the Isaac Sim 6.2 sensor asset by URL (as Isaac Sim's own `Lidar.create`
    does). The machine running the simulation needs internet access, or a local mirror of the Isaac Sim assets.

!!! warning "metersPerUnit mismatches"
    Some robot USDs declare `metersPerUnit = 0.01` although they are modelled in metres. When a sensor asset is
    referenced into such a robot, Kit rescales it by 100 (an 8.7 m LiDAR shell around the robot). The script
    detects a LiDAR larger than the chassis and resets its scale:
    `LiDAR was 8.70 wide on a 0.51 chassis (unit rescale (100.0, 100.0, 100.0) from a metersPerUnit mismatch) -> scale reset to 1`.

## Use your own graphs instead

Anything you build in the Isaac Sim GUI (the ROS 2 OmniGraph shortcuts for Camera, RTX Lidar, TF, Odometry,
Clock …, or the Action Graph editor) and save **inside the robot USD** works the same way with the launch file. Point relationships
(`targetPrim`, `chassisPrim`, `cameraPrim`) at prims *inside* the robot so they follow the robot when it is
referenced at `/World/Robot`.
