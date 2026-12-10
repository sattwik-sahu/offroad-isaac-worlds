"""Spawn an off-road world and a robot in Isaac Sim, then let the robot's own ROS 2 graphs do the talking.

    ros2 launch offroad_sim_bringup spawn.launch.py world:=w2 robot:=jackal start:=s3      # names from this repo
    ros2 launch offroad_sim_bringup spawn.launch.py \
        world_usd:=/any/world.usda robot_usd:=/any/robot.usd x:=-44.0 y:=-43.0 yaw:=45.0  # or explicit files

Isaac Sim runs as a child process (python.sh tools/spawn_sim.py ...). The environment handed to it is the launch
environment with every pixi / conda path stripped, so Isaac Sim loads its *bundled* ROS 2 Jazzy libraries (the same
approach as isaacsim_bringup in IsaacSim-ros_workspaces). Both sides talk over DDS with the RMW given by `rmw`
(default rmw_fastrtps_cpp: Isaac Sim ships FastDDS and CycloneDDS, not Zenoh), so set the same RMW in the shell where
you run ros2 CLI tools / your navigation stack.

Arguments
  world           world name or prefix in worlds/ (w2, w2_woodland_dry); ignored if world_usd is given
  robot           robot name in robots/ (jackal -> robots/jackal/**/jackal_ros.usd[a]); ignored if robot_usd is given
  start           spawn point from worlds/<w>/nav/experiments.yaml (s1, s2, ...); x/y/yaw override it
  world_usd       world root file (worlds/<w>/<w>.usda), its packed <w>.usdz, or a USD saved from it          
  robot_usd       robot USD with its ROS 2 OmniGraphs (cmd_vel, odom, tf, sensors)
  x, y, yaw       spawn pose in the world frame (m, m, deg); empty = the world's spawn marker
  z               absolute z; empty = terrain height under the robot + clearance
  robot_prim      prim path for the robot (default /World/Robot)
  headless        true -> no window (rendering for sensors still runs)
  isaac_sim_path  Isaac Sim install root (default $ISAAC_SIM_PATH, then ~/isaacsim)
  rmw             RMW for Isaac Sim (rmw_fastrtps_cpp | rmw_cyclonedds_cpp)
  no_eggs         true -> deactivate /World/EasterEggs if present
  duration        stop Isaac Sim after N simulated seconds (0 = run until closed)
  rviz            true -> also start rviz2 with use_sim_time
"""
import glob
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _under(path, roots):
    try:
        rp = os.path.realpath(os.path.expanduser(path))
        return any(os.path.commonpath([rp, r]) == r for r in roots)
    except ValueError:
        return False


def isaac_env(rmw):
    """The current environment minus pixi / conda activation, so Isaac Sim uses its bundled ROS 2 libraries."""
    env = dict(os.environ)
    roots = [os.path.realpath(env[v]) for v in ("CONDA_PREFIX", "PIXI_PROJECT_ROOT") if env.get(v)]
    for var in ("PATH", "PYTHONPATH", "LD_LIBRARY_PATH", "LD_PRELOAD", "PKG_CONFIG_PATH", "QT_PLUGIN_PATH"):
        if env.get(var):
            keep = [p for p in env[var].split(os.pathsep) if p and not _under(p, roots)]
            if keep:
                env[var] = os.pathsep.join(keep)
            else:
                env.pop(var)
    for var in ("AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH", "PYTHONHOME", "ROS_DISTRO",
                "ROS_PYTHON_VERSION", "ROS_VERSION", "VIRTUAL_ENV"):
        env.pop(var, None)
    for var in list(env):
        if var.startswith(("AMENT_", "COLCON_", "CONDA_", "PIXI_")):
            env.pop(var)
    env["RMW_IMPLEMENTATION"] = rmw
    env.setdefault("ROS_DOMAIN_ID", os.environ.get("ROS_DOMAIN_ID", "0"))
    return env


def repo_root():
    """$OFFROAD_ROOT (set by pixi), else the repository this (symlink-installed) launch file comes from."""
    if os.environ.get("OFFROAD_ROOT"):
        return os.environ["OFFROAD_ROOT"]
    here = os.path.dirname(os.path.realpath(__file__))           # <repo>/ros2_ws/src/offroad_sim_bringup/launch
    return os.path.normpath(os.path.join(here, "..", "..", "..", ".."))


def resolve(c):
    """world / robot / start names -> files and pose."""
    root = repo_root()
    world, robot, pose = c("world_usd"), c("robot_usd"), {}
    if not world and c("world"):
        hits = sorted(glob.glob(os.path.join(root, "worlds", c("world") + "*", "*.usda")))
        hits = [h for h in hits if os.path.basename(h)[:-5] == os.path.basename(os.path.dirname(h))]
        if not hits:
            raise RuntimeError(f"no built world matching '{c('world')}' in {root}/worlds (build it: pixi run world {c('world')})")
        world = hits[0]
    if not robot and c("robot"):
        hits = sorted(glob.glob(os.path.join(root, "robots", c("robot"), "**", f"{c('robot')}_ros.usd*"), recursive=True),
                      key=lambda h: h.count(os.sep))
        if not hits:
            raise RuntimeError(f"no robots/{c('robot')}/**/{c('robot')}_ros.usd[a|c] (make one: docs, Tutorials > Jackal)")
        robot = hits[0]
    if c("start"):
        ex = os.path.join(os.path.dirname(os.path.expanduser(world)), "nav", "experiments.yaml")
        if world.endswith(".usdz"):                     # packed world: nav/ is inside the package
            import zipfile
            with zipfile.ZipFile(os.path.expanduser(world)) as z:
                ex = os.path.dirname(z.namelist()[0]) + "/nav/experiments.yaml"
                txt = z.read(ex) if ex in z.namelist() else None
        else:
            txt = open(ex).read() if os.path.exists(ex) else None
        if txt is None:
            raise RuntimeError(f"start:={c('start')} needs {ex} (pixi run experiments worlds/<w>)")
        p = yaml.safe_load(txt)["points"].get(c("start"))
        if p is None or not c("start").startswith("s"):
            raise RuntimeError(f"start:={c('start')}: use a spawn point s1..sN from {ex}")
        pose = dict(x=str(p["x"]), y=str(p["y"]), yaw=str(p.get("yaw_deg", 0.0)))
    return world, robot, pose


def launch_isaac(context):
    c = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    isaac = c("isaac_sim_path") or os.environ.get("ISAAC_SIM_PATH") or os.path.expanduser("~/isaacsim")
    py = os.path.join(os.path.expanduser(isaac), "python.sh")
    script = os.path.join(get_package_share_directory("offroad_sim_bringup"), "scripts", "spawn_sim.py")
    if not os.path.exists(py):
        raise RuntimeError(f"Isaac Sim python.sh not found at {py}; pass isaac_sim_path:=<install root>")
    world, robot, pose = resolve(c)
    for k, v in (("world", world), ("robot", robot)):
        if not v:
            raise RuntimeError(f"{k}:=<name> or {k}_usd:=<path> is required")
        if not os.path.exists(os.path.expanduser(v)):
            raise RuntimeError(f"{k} file does not exist: {v}")
    wrapper = os.path.join(get_package_share_directory("offroad_sim_bringup"), "scripts", "run_isaac.py")
    cmd = ["python3", wrapper, py, script, "--world", os.path.expanduser(world), "--robot", os.path.expanduser(robot),
           "--prim", c("robot_prim")]
    for k in ("x", "y", "yaw", "z"):
        v = c(k) or pose.get(k, "")
        if v != "":
            cmd += [f"--{k}", v]
    if c("headless").lower() == "true":
        cmd.append("--headless")
    if c("no_eggs").lower() == "true":
        cmd.append("--no-eggs")
    if float(c("duration") or 0) > 0:
        cmd += ["--duration", c("duration")]
    return [
        LogInfo(msg=f"[offroad_sim_bringup] {' '.join(cmd)}  (RMW={c('rmw')})"),
        ExecuteProcess(cmd=cmd, env=isaac_env(c("rmw")), output="screen", name="isaac_sim",
                       sigterm_timeout="3", sigkill_timeout="30"),   # run_isaac.py needs <= 20 s to stop Isaac Sim
    ]


def generate_launch_description():
    args = [
        DeclareLaunchArgument("world", default_value="", description="world name in worlds/ (e.g. w2)"),
        DeclareLaunchArgument("robot", default_value="", description="robot name in robots/ (e.g. jackal)"),
        DeclareLaunchArgument("start", default_value="", description="spawn point s1..sN from nav/experiments.yaml"),
        DeclareLaunchArgument("world_usd", default_value="", description="world USD (root .usda or a saved copy)"),
        DeclareLaunchArgument("robot_usd", default_value="", description="robot USD with ROS 2 OmniGraphs"),
        DeclareLaunchArgument("x", default_value="", description="spawn x (m); empty = world spawn marker"),
        DeclareLaunchArgument("y", default_value="", description="spawn y (m); empty = world spawn marker"),
        DeclareLaunchArgument("yaw", default_value="", description="spawn heading (deg); empty = marker heading"),
        DeclareLaunchArgument("z", default_value="", description="absolute z (m); empty = terrain + clearance"),
        DeclareLaunchArgument("robot_prim", default_value="/World/Robot"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("isaac_sim_path", default_value=""),
        DeclareLaunchArgument("rmw", default_value="rmw_fastrtps_cpp"),
        DeclareLaunchArgument("no_eggs", default_value="false"),
        DeclareLaunchArgument("duration", default_value="0"),
        DeclareLaunchArgument("rviz", default_value="false"),
    ]
    rviz_cfg = os.path.join(get_package_share_directory("offroad_sim_bringup"), "config", "offroad.rviz")
    return LaunchDescription(args + [
        OpaqueFunction(function=launch_isaac),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
             arguments=["-d", rviz_cfg] if os.path.exists(rviz_cfg) else [],
             parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
