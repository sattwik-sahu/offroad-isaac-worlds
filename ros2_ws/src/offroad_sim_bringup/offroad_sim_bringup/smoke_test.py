"""ROS 2 smoke test for a robot spawned with spawn.launch.py.

    ros2 run offroad_sim_bringup smoke_test --ros-args -p cmd_vel:=/cmd_vel -p odom:=/odom -p linear:=0.8 -p seconds:=6

1. waits for /clock (Isaac Sim is up and playing),
2. lists every topic Isaac Sim publishes and measures the rate of the sensor topics,
3. drives forward with `linear` m/s (and `angular` rad/s) for `seconds`, then stops,
4. checks the sensor *content*: camera images are not blank, depth and LiDAR see the world (not the robot's own
   body or a sensor housing): median range and the share of returns closer than 0.3 m,
5. checks the odometry moved (if an odometry topic exists).
Exit code 0 = pass. With -p save_dir:=<dir> the last RGB / depth image is written there (PNG).
"""
import math
import os
import sys
import time

import numpy as np

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

SENSOR_TYPES = ("sensor_msgs/msg/Image", "sensor_msgs/msg/PointCloud2", "sensor_msgs/msg/LaserScan",
                "sensor_msgs/msg/Imu", "sensor_msgs/msg/CameraInfo", "nav_msgs/msg/Odometry", "tf2_msgs/msg/TFMessage")


class Smoke(Node):
    def __init__(self):
        super().__init__("offroad_smoke_test")
        self.declare_parameter("cmd_vel", "/cmd_vel")
        self.declare_parameter("odom", "/odom")
        self.declare_parameter("linear", 0.8)
        self.declare_parameter("angular", 0.0)
        self.declare_parameter("seconds", 6.0)
        self.declare_parameter("timeout", 120.0)
        self.declare_parameter("discover", 20.0)
        self.declare_parameter("save_dir", "")
        self.last = {}
        self.p = lambda n: self.get_parameter(n).value
        self.sim_time = None
        self.odom = []
        self.counts = {}
        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.create_subscription(Odometry, self.p("odom"), self._on_odom, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, self.p("cmd_vel"), 10)

    def _on_clock(self, m):
        self.sim_time = m.clock.sec + m.clock.nanosec * 1e-9

    def _on_odom(self, m):
        q = m.pose.pose.position
        self.odom.append((self.sim_time or 0.0, q.x, q.y, q.z))

    def _count(self, topic):
        def cb(m):
            self.counts[topic] = self.counts.get(topic, 0) + 1
            self.last[topic] = m
        return cb

    def spin_for(self, secs):
        end = time.time() + secs
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self):
        log = self.get_logger().info
        t0 = time.time()
        log("waiting for /clock ...")
        while self.sim_time is None and time.time() - t0 < self.p("timeout"):
            rclpy.spin_once(self, timeout_sec=0.2)
        if self.sim_time is None:
            self.get_logger().error("no /clock: is Isaac Sim running and playing (same RMW / ROS_DOMAIN_ID)?")
            return False
        log(f"/clock ok (sim time {self.sim_time:.2f} s)")

        # sensor publishers appear once their render products have produced a frame: keep discovering for a while
        import importlib
        subs, seen = [], set()
        end = time.time() + self.p("discover")
        while time.time() < end:
            for name, types in self.get_topic_names_and_types():
                if name in seen or types[0] not in SENSOR_TYPES:
                    continue
                seen.add(name)
                pkg, _, cls = types[0].split("/")
                msg = getattr(importlib.import_module(f"{pkg}.msg"), cls)
                subs.append(self.create_subscription(msg, name, self._count(name), qos_profile_sensor_data))
            rclpy.spin_once(self, timeout_sec=0.2)
        self.counts.clear()
        c0 = self.sim_time
        self.spin_for(5.0)
        dt_sim = max((self.sim_time or c0) - c0, 1e-6)
        topics = self.get_topic_names_and_types()
        log(f"topics (rates over {dt_sim:.1f} s of sim time):")
        for name, types in sorted(topics):
            rate = self.counts.get(name)
            r = f"  {rate / dt_sim:6.1f} Hz" if rate else ""
            log(f"  {name:40s} {types[0]}{r}")
        self.report = {name: round(self.counts.get(name, 0) / dt_sim, 1) for name, _ in topics}

        content_ok = self.check_content()

        tw = Twist()
        tw.linear.x = float(self.p("linear"))
        tw.angular.z = float(self.p("angular"))
        n0 = len(self.odom)
        log(f"driving {self.p('cmd_vel')}: v={tw.linear.x} m/s, w={tw.angular.z} rad/s for {self.p('seconds')} s")
        end = time.time() + self.p("seconds")
        while time.time() < end:
            self.pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.pub.publish(Twist())
        self.spin_for(1.0)
        if len(self.odom) > n0 + 1:
            a, b = self.odom[n0], self.odom[-1]
            d = math.hypot(b[1] - a[1], b[2] - a[2])
            log(f"odometry moved {d:.2f} m in {b[0] - a[0]:.1f} s of sim time "
                f"(commanded {tw.linear.x:.2f} m/s -> {d / max(b[0] - a[0], 1e-6):.2f} m/s achieved)")
            ok = d > 0.2 * abs(tw.linear.x) * self.p("seconds") or abs(tw.linear.x) < 1e-3
        else:
            log(f"no messages on {self.p('odom')}; cannot check motion (the cmd_vel was published)")
            ok = True
        if not ok:
            log("FAIL: the robot did not move")
        elif not content_ok:
            log("FAIL: sensor content check (see above)")
        else:
            log("PASS")
        return ok and content_ok

    def check_content(self):
        """Sanity-check the last message of every image / point-cloud topic."""
        log = self.get_logger().info
        ok = True
        save = self.p("save_dir")
        for topic, m in sorted(self.last.items()):
            t = type(m).__name__
            if t == "Image" and m.encoding in ("rgb8", "rgba8", "bgr8", "bgra8"):
                ch = 4 if m.encoding.endswith("a8") else 3
                im = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * ch]
                im = im.reshape(m.height, m.width, ch)[:, :, :3]
                std = float(im.std())
                dark = float((im.max(axis=2) < 10).mean())     # share of (almost) black pixels
                good = std > 4.0 and dark < 0.4
                why = "ok" if good else ("BLANK image" if std <= 4.0 else "BLOCKED view (mostly black)")
                log(f"  content {topic}: {m.width}x{m.height} {m.encoding}, mean {im.mean():.0f}, std {std:.1f}, "
                    f"{100 * dark:.0f} % black -> {why}")
                ok &= good
                if save:
                    self._save(save, topic, im[:, :, ::-1] if m.encoding.startswith("bgr") else im)
            elif t == "Image" and m.encoding == "32FC1":
                d = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.step // 4)[:, :m.width]
                v = d[np.isfinite(d) & (d > 0)]
                med = float(np.median(v)) if v.size else 0.0
                near = float((v < 0.3).mean()) if v.size else 1.0
                good = v.size > 0.2 * d.size and near < 0.5
                log(f"  content {topic}: depth median {med:.2f} m, {100 * near:.0f} % closer than 0.3 m"
                    f" -> {'ok' if good else 'BLOCKED view'}")
                ok &= good
                if save and v.size:
                    vis = np.clip(255 * (1 - np.nan_to_num(d, nan=0, posinf=0) / max(2 * med, 1e-3)), 0, 255)
                    self._save(save, topic, np.repeat(vis.astype(np.uint8)[:, :, None], 3, 2))
            elif t == "PointCloud2":
                from sensor_msgs_py import point_cloud2
                xyz = point_cloud2.read_points_numpy(m, field_names=("x", "y", "z"), skip_nans=True)
                r = np.linalg.norm(xyz, axis=1) if len(xyz) else np.zeros(0)
                med = float(np.median(r)) if r.size else 0.0
                near = float((r < 0.3).mean()) if r.size else 1.0
                # a shell around the sensor (e.g. its own housing) shows up as many returns at one range
                shell = float(np.bincount((r / 0.1).astype(int)).max() / r.size) if r.size else 1.0
                good = r.size > 100 and near < 0.5 and shell < 0.25
                log(f"  content {topic}: {r.size} points, median range {med:.2f} m, {100 * near:.0f} % closer than 0.3 m, "
                    f"{100 * shell:.0f} % in one 10 cm range bin -> {'ok' if good else 'BLOCKED / empty'}")
                ok &= good
        return ok

    def _save(self, d, topic, rgb):
        from PIL import Image
        os.makedirs(d, exist_ok=True)
        f = os.path.join(d, topic.strip("/").replace("/", "_") + ".png")
        Image.fromarray(np.ascontiguousarray(rgb)).save(f)
        self.get_logger().info(f"  saved {f}")


def main():
    rclpy.init()
    node = Smoke()
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
