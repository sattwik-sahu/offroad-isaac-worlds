# Smoke test

`offroad_sim_bringup smoke_test` checks a running simulation end to end over ROS 2:

1. waits for `/clock` (Isaac Sim is up and playing, same RMW and domain);
2. discovers topics for 20 s (sensor publishers appear after their first rendered frame) and measures the rate
   of every sensor topic over 5 s of sim time;
3. checks the sensor **content**, not just the rates: RGB images must not be blank; depth images and LiDAR clouds
   must see the world rather than the robot's own body or a sensor housing (median range, and fewer than half of
   the returns closer than 0.3 m);
4. publishes `cmd_vel` (default 0.8 m/s straight) for 8 s, then zero;
5. checks that `/odom` moved. Exit code 0 = pass.

With `-p save_dir:=snap/` it also writes the last RGB and depth image as PNG.

```bash
# terminal 1 (pixi shell, FastDDS — see "Pixi + Jazzy setup")
ros2 launch offroad_sim_bringup spawn.launch.py headless:=true \
    world_usd:=$PWD/../worlds/w2_woodland_dry/w2_woodland_dry.usda robot_usd:=$PWD/../robots/jackal/jackal_ros.usda

# terminal 2
ros2 run offroad_sim_bringup smoke_test --ros-args -p linear:=0.8 -p seconds:=8.0
```

## Results on the test machine

=== "Jackal in W2 (open woodland)"

    ```text
    waiting for /clock ...
    /clock ok (sim time 0.07 s)
    topics (rates over 2.1 s of sim time):
      /camera/camera_info                      sensor_msgs/msg/CameraInfo    60.0 Hz
      /camera/depth                            sensor_msgs/msg/Image    57.1 Hz
      /camera/rgb                              sensor_msgs/msg/Image    57.6 Hz
      /clock                                   rosgraph_msgs/msg/Clock
      /cmd_vel                                 geometry_msgs/msg/Twist
      /imu                                     sensor_msgs/msg/Imu    60.0 Hz
      /joint_states                            sensor_msgs/msg/JointState
      /lidar/points                            sensor_msgs/msg/PointCloud2    10.2 Hz
      /odom                                    nav_msgs/msg/Odometry    60.0 Hz
      /tf                                      tf2_msgs/msg/TFMessage    60.0 Hz
      content /camera/depth: depth median 4.86 m, 0 % closer than 0.3 m -> ok
      content /camera/rgb: 640x480 rgb8, mean 128, std 49.7, 1 % black -> ok
      content /lidar/points: 24242 points, median range 5.55 m, 0 % closer than 0.3 m, 4 % in one 10 cm range bin -> ok
    driving /cmd_vel: v=0.8 m/s, w=0.0 rad/s for 8.0 s
    odometry moved 2.76 m in 3.8 s of sim time (commanded 0.80 m/s -> 0.72 m/s achieved)
    PASS
    ```

    ![Jackal camera/rgb](../assets/media/jackal_camera_rgb.jpg){ width="49%" }
    ![Jackal camera/depth](../assets/media/jackal_camera_depth.jpg){ width="49%" }

=== "Warthog in W6 (snow)"

    ```text
    waiting for /clock ...
    /clock ok (sim time 0.07 s)
    topics (rates over 1.9 s of sim time):
      /camera/camera_info                      sensor_msgs/msg/CameraInfo    60.5 Hz
      /camera/depth                            sensor_msgs/msg/Image    58.9 Hz
      /camera/rgb                              sensor_msgs/msg/Image    56.8 Hz
      /clock                                   rosgraph_msgs/msg/Clock
      /cmd_vel                                 geometry_msgs/msg/Twist
      /imu                                     sensor_msgs/msg/Imu    60.5 Hz
      /joint_states                            sensor_msgs/msg/JointState
      /lidar/points                            sensor_msgs/msg/PointCloud2    10.5 Hz
      /odom                                    nav_msgs/msg/Odometry    60.5 Hz
      /tf                                      tf2_msgs/msg/TFMessage    60.5 Hz
      content /camera/depth: depth median 14.22 m, 0 % closer than 0.3 m -> ok
      content /camera/rgb: 640x480 rgb8, mean 85, std 55.7, 5 % black -> ok
      content /lidar/points: 27419 points, median range 7.75 m, 0 % closer than 0.3 m, 6 % in one 10 cm range bin -> ok
    driving /cmd_vel: v=1.5 m/s, w=0.0 rad/s for 8.0 s
    odometry moved 4.57 m in 3.4 s of sim time (commanded 1.50 m/s -> 1.34 m/s achieved)
    PASS
    ```

    ![Warthog camera/rgb](../assets/media/warthog_camera_rgb.jpg){ width="49%" }
    ![Warthog camera/depth](../assets/media/warthog_camera_depth.jpg){ width="49%" }

Images: the last `camera/rgb` and `camera/depth` frames (`save_dir`); depth is shown brighter = nearer, sky
black.

Rates are per **simulated** second. With an RTX camera and an RTX LiDAR rendering every frame, the simulation
runs slower than real time on a single RTX A4500 (here about 0.45× real time), so drive commands should be time-stamped
with `/clock` (`use_sim_time:=true` in your nodes).

## Parameters

| Parameter | Default | |
|---|---|---|
| `cmd_vel` | `/cmd_vel` | command topic |
| `odom` | `/odom` | odometry topic |
| `linear`, `angular` | 0.8, 0.0 | command (m/s, rad/s) |
| `seconds` | 8.0 | wall-clock seconds to drive |
| `timeout` | 120.0 | seconds to wait for `/clock` (first start compiles shaders: allow a few minutes) |
| `discover` | 20.0 | seconds to keep discovering topics |
| `save_dir` | *(empty)* | write the last RGB / depth image of each camera here |

## Drive it yourself

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard            # in a pixi shell
ros2 run rviz2 rviz2 --ros-args -p use_sim_time:=true           # fixed frame: odom; add PointCloud2 /lidar/points, Image /camera/rgb
```
