# Jackal with camera, LiDAR and odometry: a GUI walkthrough

This tutorial builds a ROS 2-ready Clearpath Jackal entirely in the Isaac Sim GUI: no scripts and no changes
to your Isaac Sim install. The finished robot:

| | ROS 2 | Frame |
|---|---|---|
| Front RGB-D camera | `/camera/rgb`, `/camera/depth`, `/camera/camera_info` | `front_camera` |
| Ouster OS1 LiDAR (RTX) | `/lidar/points` | `lidar` |
| Odometry | `/odom`, TF `world → odom → base_link` | `base_link` |
| Robot TF | `base_link → wheels, front_camera, lidar` | |
| Wheel states | `/joint_states` | |
| Drive | `/cmd_vel` (`geometry_msgs/Twist`) | |

<video src="../assets/media/jackal_tutorial/rviz_drive.mp4" autoplay loop muted playsinline width="100%"></video>

*The result in RViz: the Jackal in W2 driving on `/cmd_vel`, with its LiDAR cloud, odometry trail, TF and the front
camera (top left).*

It takes about 20 minutes. Every step is a menu or a field in a panel, and the same steps work for any wheeled
robot with a ROS 2 description ([which robots?](rovers.md)).

## 0. Two terminals

```bash
# terminal 1: publish the Jackal's URDF (robot_state_publisher)
pixi run description jackal

# terminal 2: Isaac Sim, with ROS 2 and the description's meshes visible to it
pixi run isaacsim
```

`pixi run isaacsim` starts your normal `$ISAAC_SIM_PATH/isaac-sim.sh`. It only tidies the environment (see
[Pixi + ROS 2](../ros2/pixi-setup.md)).

## 1. Import the robot from its ROS 2 node

1. **Window ▸ Extensions**, search `ros2 urdf`, and enable **isaacsim.ros2.urdf** (tick *Autoload* to keep it).
2. **File ▸ Import from ROS2 URDF Node**:

    | Field | Value |
    |---|---|
    | ROS 2 Node | `robot_state_publisher` → **Find Node** (it shows *ROS package paths resolved*) |
    | USD Output | `<repo>/robots/jackal/usd` (the folder must exist) |
    | Base Type | **Mobile** |
    | everything else | default |

    ![Import dialog](../assets/media/jackal_tutorial/01_import_dialog.jpg)

3. **Import**. The robot opens as its own stage, `robots/jackal/usd/jackal/jackal.usda`, with the default prim
   `/jackal`:

    ![Imported](../assets/media/jackal_tutorial/02_imported.jpg)

## 2. Three settings on the imported robot

**Physics variant.** Select `/jackal`. In **Property ▸ Variants**, set **Physics** to `physx`. The importer only
switches it for the current session. Choosing it here saves it with the file. Without it, the robot has no
physics when it is loaded into a world.

**Wheel drives: velocity control.** In the Stage tree, select the four `Physics/*_wheel_joint` prims (Ctrl+click).
In **Property ▸ Angular Drive**, set **Stiffness 0**, **Damping 10000** and **Max Force 40**. Max Force is the
wheel torque limit in N·m. The importer leaves it at infinity, which a real motor cannot do and the Newton
engine cannot handle ([Newton](../reference/newton.md)).

**Frame name.** Select `Geometry/base_link/chassis_link`. In **Property ▸ Robot Link**, set **Name Override** to
`base_link`.

??? info "Why chassis_link, and why rename it?"
    The URDF's root link `base_link` becomes a plain Xform. Physics moves the rigid body under it, `chassis_link`.
    The two are joined by an identity joint, so they are the same pose. Sensors must sit on the body that moves,
    so they go under `chassis_link`. Its TF frame is then named `base_link`, which is what ROS tools expect.

## 3. Sensors

**Front camera.**

1. Select `chassis_link`, then **Create ▸ Camera**. In the Stage tree, drag the new `Camera` onto `chassis_link`
   and rename it `front_camera`.
2. In **Property ▸ Transform**, set Translate `(0.22, 0, 0.228)` and Rotate `(90, 0, -90)`. A USD camera looks
   down its −Z axis, so this rotation points it along the robot's +X.
3. In **Property ▸ Camera**, set Focal Length `14` (about 75° horizontal field of view) and Clipping Range
   `0.05 – 200`.

**LiDAR.** With `chassis_link` selected, **Create ▸ Sensors ▸ RTX Lidar ▸ Ouster ▸ OS1**. Rename the new `OS1`
prim to `lidar` and set its Translate to `(0, 0, 0.268)`. That is on top of the chassis, above the camera.

![Sensors](../assets/media/jackal_tutorial/04_sensors.jpg)

Any other sensor from **Create ▸ Sensors** works the same way. That menu has cameras (RealSense, ZED X,
Orbbec, …), RTX LiDARs (Ouster, HESAI, SICK, …) and an IMU.

## 4. ROS 2 graphs from the menus

Everything here is under **Tools ▸ Robotics ▸ ROS 2 OmniGraphs**. Put every graph under `/jackal/ROS2/…` so the
graphs live inside the robot and travel with it into any world. Fields not listed keep their defaults.

**Camera**

| Field | Value |
|---|---|
| Graph Path | `/jackal/ROS2/camera` |
| Camera Prim | `/jackal/Geometry/base_link/chassis_link/front_camera` (or **Add** and pick it) |
| Frame ID | `front_camera` |
| Node Namespace | `camera` |
| RGB ✓, RGB Topic | `rgb` |
| Depth ✓, Depth Topic | `depth` |

![Camera graph](../assets/media/jackal_tutorial/05_camera_graph.jpg)

**RTX Lidar**

| Field | Value |
|---|---|
| Graph Path | `/jackal/ROS2/lidar` |
| Lidar Prim | `…/chassis_link/lidar/sensor` |
| Frame ID | `lidar` |
| Node Namespace | `lidar` |
| Laser Scan | off (it is a 3-D LiDAR) |
| Point Cloud ✓, Point Cloud Topic | `points` |

![Lidar graph](../assets/media/jackal_tutorial/06_lidar_graph.jpg)

**Odometry Publisher**: `world → odom → base_link` and `/odom`

| Field | Value |
|---|---|
| Graph Path | `/jackal/ROS2/odometry` |
| Publish Robot's TF? | ✓ |
| Robot Articulation Root | `/jackal/Geometry/base_link/chassis_link` |
| Chassis Link Prim | `/jackal/Geometry/base_link` (its name becomes the odometry child frame) |

![Odometry graph](../assets/media/jackal_tutorial/07_odometry_graph.jpg)

Then fix the robot's TF tree to hang off the moving body and include the sensors. In the Stage tree, select
`/jackal/ROS2/odometry/ComputeTFRobot`. In **Property**:

* **parentPrim**: `…/chassis_link`
* **targetPrims**: the four `…/chassis_link/*_wheel_link` prims, `…/front_camera` and `…/lidar`. Remove
  `chassis_link` itself from the list: it is the parent.

![TF tree node](../assets/media/jackal_tutorial/07b_tf_tree_node.jpg)

**Joint States**

| Field | Value |
|---|---|
| Graph Path | `/jackal/ROS2/joint_states` |
| Articulation Root | `…/chassis_link` |
| Publisher ✓, Publisher Topic | `joint_states` |

![Joint states graph](../assets/media/jackal_tutorial/07c_joint_states.jpg)

## 5. Drive with `/cmd_vel`

**Tools ▸ Robotics ▸ OmniGraph Controllers ▸ Differential Controller**

| Field | Jackal | Husky |
|---|---|---|
| graph path | `/jackal/ROS2/drive` | |
| Robot Prim | `…/chassis_link` | |
| wheel radius | `0.098` | `0.1651` |
| distance between wheels | `0.37559` | `0.555` |
| Left / Right Joint Name | `front_left_wheel_joint` / `front_right_wheel_joint` | same names |

![Differential controller](../assets/media/jackal_tutorial/08_diff_controller.jpg)

The dialog drives two wheels and has no ROS input. A skid-steer robot also needs its rear wheels driven and a
`cmd_vel` subscriber. Right-click `/jackal/ROS2/drive` in the Stage tree and choose **Open Graph**. Then add
these nodes from the node list (search by name):

| Node | Set |
|---|---|
| **ROS2 Subscribe Twist** | topicName `cmd_vel` |
| **Break 3-Vector** ×2 | |
| **Articulation Controller** | targetPrim `…/chassis_link` |
| **Make Array** | arrayType `token[]`, arraySize `2`, input0 `rear_left_wheel_joint`, input1 `rear_right_wheel_joint` |

and connect them:

| From | To |
|---|---|
| On Playback Tick ▸ Tick | Subscribe Twist ▸ Exec In, *and* new Articulation Controller ▸ Exec In |
| Subscribe Twist ▸ Linear Velocity | Break 3-Vector #1 ▸ Tuple |
| Subscribe Twist ▸ Angular Velocity | Break 3-Vector #2 ▸ Tuple |
| Break #1 ▸ X | Differential Controller ▸ Linear Velocity |
| Break #2 ▸ Z | Differential Controller ▸ Angular Velocity |
| Differential Controller ▸ Velocity Command | new Articulation Controller ▸ Velocity Command |
| Make Array ▸ Array | new Articulation Controller ▸ Joint Names |

![Drive graph](../assets/media/jackal_tutorial/09_drive_graph.jpg)

The Differential Controller outputs `[left, right]` wheel speeds. The front controller gets them for the front
joints, the new one for the rear joints.

## 6. Save

**File ▸ Save As** → `robots/jackal/usd/jackal/jackal_ros.usda`, next to the imported `jackal.usda`. All paths
inside stay relative, so the folder can be moved or zipped as a whole.

![Saved](../assets/media/jackal_tutorial/10_saved.jpg)

## 7. Drive it in a world

```bash
pixi run sim w2 jackal s1 rviz:=true     # world W2, spawn point s1, RViz with this tutorial's displays
pixi run teleop                          # second terminal: keyboard -> /cmd_vel
```

![RViz](../assets/media/jackal_tutorial/rviz_result.jpg)

Check from a `pixi shell`:

```bash
ros2 topic hz /lidar/points                    # 10 Hz sim time (lower on the wall clock if the sim runs < real time)
ros2 run tf2_ros tf2_echo world base_link      # robot pose in the world/map frame
ros2 run tf2_tools view_frames                 # world -> odom -> base_link -> wheels, front_camera, lidar
```

Measured on an RTX A4500 in W2, headless: camera 17–20 Hz, odom/TF/joint states 18–25 Hz, LiDAR 10 Hz in sim time.
In the world, `world` coincides with the frame of `nav/occupancy.yaml` and `nav/experiments.yaml`, because
the spawn launch places `odom` at the spawn pose.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| *Import from ROS2 URDF Node* missing from **File** | enable `isaacsim.ros2.urdf` (step 1) |
| Meshes missing after import, "package not found" | start Isaac Sim with `pixi run isaacsim` while `pixi run description` runs |
| No `/odom`, no wheel TFs, robot does not drive; log says *not a valid rigid body or articulation* | the Physics variant was not saved: step 2 |
| "duplicate child frame 'base_link'" warning | `chassis_link` is still in `ComputeTFRobot` ▸ targetPrims |
| Robot drives sluggishly or does not turn | wheel drive damping still 0 (step 2), or the rear controller is not connected |
| Camera image black for the first seconds | RTX warm-up; it starts after a few frames |
| "ROS2 Bridge startup failed … librcutils.so" | `ROS_DISTRO` was exported for Isaac Sim. Start it with `pixi run isaacsim` |

!!! note "Reproducing the screenshots"
    `tools/docs/gui_jackal.py` replays this tutorial in a live Isaac Sim window (menu clicks via `omni.kit.ui_test`)
    and saves the screenshots. It is how this page was produced and checked against Isaac Sim 6.2. You don't
    need it to follow the tutorial.
