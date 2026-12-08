# Which robots can I use?

Any wheeled robot with a URDF / xacro description works. It goes through the same three GUI steps as the
[Jackal tutorial](jackal.md): **import** it from its ROS 2 description, **add sensors**, then **add the ROS 2
graphs**. The table lists rovers whose ROS 2 descriptions are open source.

## Open-source ROS 2 descriptions

| Robot | Drive | Size / mass | Description package | How to get it | Notes |
|---|---|---|---|---|---|
| **Clearpath Jackal** (J100) | 4WD skid-steer | 0.51 × 0.43 m, 17 kg | `clearpath_platform_description` (`j100`) | **in this repo's pixi env**: `robots/jackal/` | the [tutorial](jackal.md) robot; validated in all six worlds |
| **Clearpath Husky** (A200) | 4WD skid-steer | 0.99 × 0.67 m, 50 kg | same package (`a200`) | **in pixi**: `robots/husky/` | outdoor workhorse, 0.33 m wheels |
| **Clearpath Warthog** (W200) | 4WD skid-steer, amphibious | 1.52 × 1.38 m, 590 kg (as modelled in its URDF) | same package (`w200`) | **in pixi**: `robots/warthog/` | validated in W3 and W6 ([Warthog notes](warthog.md)) |
| Clearpath Husky A300, Dingo, Ridgeback | skid / diff / omni | | same package (`a300`, `dd100`, `do100`, `r100`) | in pixi | Dingo and Ridgeback are indoor platforms |
| Husarion Panther / Lynx | 4WD skid-steer | ~0.8 m, ~55 kg | [`husarion_ugv_description`](https://index.ros.org/p/husarion_ugv_description/) | clone `husarion_ugv_ros` (jazzy) into `ros2_ws/src` | rugged outdoor UGVs; not tested here |
| Husarion ROSbot 2R / 3 / XL | 4WD skid / mecanum | 0.2–0.33 m | [`rosbot_description`](https://docs.ros.org/en/jazzy/p/rosbot_description/) | clone `rosbot_ros` (jazzy) into `ros2_ws/src` | small; not tested here |
| Leo Rover | 4WD rocker | ~0.45 m, ~6.5 kg | [`leo_description`](https://index.ros.org/p/leo_description/) | clone `leo_common-ros2` into `ros2_ws/src` | planetary-style rocker bogie; not tested here |
| TurtleBot 3 | differential | 0.14–0.3 m | `turtlebot3_description` | `pixi add ros-jazzy-turtlebot3-description` | indoor only (too small for these worlds) |

"In pixi" means the package comes with `pixi install` (RoboStack). For packages that are not on RoboStack, clone
the source into `ros2_ws/src/` and run `pixi run build`. Their `package://` meshes then resolve from
`ros2_ws/install`.

Isaac Sim's own asset library also ships ready USD robots, so no import is needed. Drag one in from the
**Content ▸ Isaac Sim ▸ Robots** browser and start the tutorial at step 3: Clearpath Jackal and Dingo,
AgileX Limo, NVIDIA Nova Carter and Leatherback. It also has the quadrupeds Unitree Go2 and ANYmal C.

## Adding a robot to this repository

1. Make `robots/<name>/<name>.urdf.xacro` that instantiates the platform macro, like `robots/husky/husky.urdf.xacro`:

    ```xml
    <robot name="husky" xmlns:xacro="http://www.ros.org/wiki/xacro">
      <xacro:include filename="$(find clearpath_platform_description)/urdf/common.urdf.xacro"/>
      <xacro:include filename="$(find clearpath_platform_description)/urdf/a200/a200.urdf.xacro"/>
      <xacro:a200/>
    </robot>
    ```

2. `pixi run description <name>`, then follow the [Jackal tutorial](jackal.md) from step 1 with the robot's own
   wheel joint names, wheel radius and track width (in the xacro, or in Isaac Sim's **Property** panel).
3. Save the result as `robots/<name>/usd/<name>/<name>_ros.usda`.
4. Drive it with `pixi run sim w3 <name> s2`.

!!! tip "Quadrupeds"
    Legged robots use the same sensor and ROS 2 graph steps (camera, LiDAR, odometry, TF). What changes is the
    controller: a wheel Differential Controller is replaced by a locomotion policy (e.g. Isaac Lab's Go2 or
    ANYmal policy) that turns `cmd_vel` into joint targets. The worlds, the spawn launch and
    `experiments.yaml` work unchanged. Keep `robot_radius_m` in mind: the pairs are planned for 0.9 m.
