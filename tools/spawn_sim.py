"""Open an off-road world, spawn a robot USD at a pose on the terrain, enable the ROS 2 bridge and run.

This is what the ROS 2 launch file (ros2_ws/src/offroad_sim_bringup) starts. It can also be run directly:

    ~/isaacsim/python.sh tools/spawn_sim.py \
        --world worlds/w2_woodland_dry/w2_woodland_dry.usda \
        --robot /path/to/warthog.usd --x -44 --y -43 --yaw 45 [--headless]

What happens:
  1. the ROS 2 bridge extension is enabled *before* anything is loaded, so OmniGraph ROS 2 nodes saved in the robot
     USD (cmd_vel subscriber, odometry / TF / camera / LiDAR publishers ...) resolve and run;
  2. the world's root file is opened as the stage (keeps its PhysicsScene, materials, lighting, time codes);
  3. the robot is referenced at --prim, placed at (x, y, ground(x, y) + clearance) with heading --yaw. The ground
     height comes from the world's nav/heightmap.npy (same grid as the terrain mesh); --z overrides it;
  4. any PhysicsScene the robot brought along is deactivated (the world owns the only one);
  5. a /clock publisher is added (use_sim_time:=true on the ROS side), then the timeline plays until the app closes
     (or for --duration seconds).
"""
import argparse
import io
import json
import math
import os
import sys

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--world", required=True, help="world root USD (worlds/<w>/<w>.usda) or a USD saved from it")
ap.add_argument("--robot", required=True, help="robot USD (articulation + its ROS 2 OmniGraphs)")
ap.add_argument("--x", type=float, default=None, help="spawn x (m); default: the world's spawn marker")
ap.add_argument("--y", type=float, default=None, help="spawn y (m); default: the world's spawn marker")
ap.add_argument("--yaw", type=float, default=None, help="heading (deg, CCW from +x); default: spawn marker heading")
ap.add_argument("--z", type=float, default=None, help="absolute z of the robot frame (default: terrain + clearance)")
ap.add_argument("--clearance", type=float, default=0.05, help="gap between the robot's lowest point and the ground (m)")
ap.add_argument("--prim", default="/World/Robot", help="prim path for the robot")
ap.add_argument("--headless", action="store_true")
ap.add_argument("--duration", type=float, default=0.0, help="stop after N simulated seconds (0 = run until closed)")
ap.add_argument("--no-clock", action="store_true", help="do not add the /clock publisher")
ap.add_argument("--no-play", action="store_true", help="load and place only; press Play yourself")
ap.add_argument("--no-eggs", action="store_true", help="deactivate /World/EasterEggs if the world has it")
ap.add_argument("--save", default=None, help="also save the composed stage (world + robot) to this USD path")
args, _unknown = ap.parse_known_args()        # ros2 launch appends --ros-args ...; ignore them

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless, "width": 1600, "height": 900})

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
app.update()

import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402


def log(*a):
    print("[spawn]", *a, flush=True)


world = os.path.abspath(args.world)
robot_usd = os.path.abspath(args.robot)
for p in (world, robot_usd):
    if not os.path.exists(p):
        log(f"ERROR: {p} does not exist")
        app.close()
        sys.exit(2)

ctx = omni.usd.get_context()
ctx.open_stage(world)
while ctx.get_stage_loading_status()[2] > 0:
    app.update()
stage = ctx.get_stage()
if world.endswith(".usdz"):                     # a packed world is read-only: put the robot etc. in the session layer
    stage.SetEditTarget(stage.GetSessionLayer())
log(f"world {world}")

if args.no_eggs and stage.GetPrimAtPath("/World/EasterEggs"):
    stage.GetPrimAtPath("/World/EasterEggs").SetActive(False)

# ------------------------------------------------------------------ ground height
# Look for nav/heightmap.npy next to the world file (also works for a world saved elsewhere if nav/ was copied).
# A packed world (<w>.usdz) carries nav/ inside the package.
def nav_file(name):
    if world.endswith(".usdz"):
        import zipfile
        with zipfile.ZipFile(world) as z:
            entry = os.path.dirname(z.namelist()[0]) + "/nav/" + name
            return io.BytesIO(z.read(entry)) if entry in z.namelist() else None
    for d in (os.path.dirname(world), os.path.dirname(os.path.dirname(world))):
        if os.path.exists(os.path.join(d, "nav", name)):
            return open(os.path.join(d, "nav", name), "rb")


Hm, HALF, RES = None, None, None
hf = nav_file("heightmap.npy")
if hf is not None:
    Hm = np.load(hf)
    mf = nav_file("metadata.json")
    meta = json.load(mf) if mf is not None else {}
    HALF = meta.get("half_size_m", (Hm.shape[0] - 1) * 0.25 / 2)
    RES = 2 * HALF / (Hm.shape[0] - 1)


def ground(x, y):
    """Terrain height (bilinear on the same grid as the terrain mesh); falls back to a downward physics raycast."""
    if Hm is not None:
        fx, fy = (x + HALF) / RES, (y + HALF) / RES
        i = int(np.clip(math.floor(fx), 0, Hm.shape[1] - 2))
        j = int(np.clip(math.floor(fy), 0, Hm.shape[0] - 2))
        ax, ay = fx - i, fy - j
        return float((Hm[j, i] * (1 - ax) + Hm[j, i + 1] * ax) * (1 - ay)
                     + (Hm[j + 1, i] * (1 - ax) + Hm[j + 1, i + 1] * ax) * ay)
    from omni.physx import get_physx_scene_query_interface
    hit = get_physx_scene_query_interface().raycast_closest(Gf.Vec3d(x, y, 500.0), Gf.Vec3d(0, 0, -1), 1000.0)
    return float(hit["position"][2]) if hit["hit"] else 0.0


# ------------------------------------------------------------------ spawn pose (default: the world's spawn marker)
x, y, yaw = args.x, args.y, args.yaw
spawn = stage.GetPrimAtPath("/World/Nav/Spawn")
if spawn and (x is None or y is None or yaw is None):
    sm = UsdGeom.Xformable(spawn).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    sp = sm.ExtractTranslation()
    x = sp[0] if x is None else x
    y = sp[1] if y is None else y
    yaw = math.degrees(math.atan2(sm[0][1], sm[0][0])) if yaw is None else yaw
x, y, yaw = x or 0.0, y or 0.0, yaw or 0.0

# ------------------------------------------------------------------ robot
if stage.GetPrimAtPath(args.prim):
    log(f"ERROR: {args.prim} already exists in the world; pick another --prim")
    app.close()
    sys.exit(2)
parent = os.path.dirname(args.prim)
if parent and parent != "/" and not stage.GetPrimAtPath(parent):
    UsdGeom.Xform.Define(stage, parent)
robot = stage.DefinePrim(args.prim, "Xform")
robot.GetReferences().AddReference(robot_usd)
app.update()

# the world owns the only PhysicsScene (and the ground)
for p in Usd.PrimRange(robot):
    if p.IsA(UsdPhysics.Scene):
        log(f"deactivating the robot's own PhysicsScene {p.GetPath()} (the world provides one)")
        p.SetActive(False)

# unit check: a robot authored in cm but referenced into a metre stage shows up 100x too large
rl = Usd.Stage.Open(robot_usd)
r_mpu = UsdGeom.GetStageMetersPerUnit(rl)
bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=False)
bodies = [p for p in Usd.PrimRange(robot) if p.HasAPI(UsdPhysics.RigidBodyAPI)] or [robot]


SENSOR_LINKS = ("imu_link", "camera_link", "lidar_link")


def body_geometry_range(bbc, body):
    """World AABB of one rigid body's own geometry: skips nested rigid bodies and sensor mounts (cameras, LiDARs)."""
    r = Gf.Range3d()
    it = iter(Usd.PrimRange(body, Usd.TraverseInstanceProxies()))
    for q in it:
        if q != body and (q.HasAPI(UsdPhysics.RigidBodyAPI) or q.GetName() in SENSOR_LINKS
                          or q.GetTypeName() in ("Camera", "OmniLidar")):
            it.PruneChildren()
            continue
        if q.IsA(UsdGeom.Gprim):
            r.UnionWith(bbc.ComputeWorldBound(q).ComputeAlignedRange())
    return r


def robot_range():
    """World AABB of the robot's links only (sensor gizmos / LiDAR housings outside the links are ignored)."""
    r = Gf.Range3d()
    for b in bodies:
        r.UnionWith(body_geometry_range(bbc, b))
    return r


rng = robot_range()
size = np.array(rng.GetSize()) if not rng.IsEmpty() else np.zeros(3)
scale = 1.0
if abs(r_mpu - 1.0) > 1e-6 and size.max() > 20.0:
    scale = r_mpu
    log(f"robot layer metersPerUnit={r_mpu} and it is {size.max():.1f} m long here -> scaling by {scale}")
elif abs(r_mpu - 1.0) > 1e-6:
    log(f"note: robot layer metersPerUnit={r_mpu} but its geometry is already metre-sized "
        f"({size.round(2).tolist()} m) -> no scaling")

xf = UsdGeom.Xformable(robot)
xf.ClearXformOpOrder()
op_t = xf.AddTranslateOp()
op_r = xf.AddRotateZOp()
if scale != 1.0:
    xf.AddScaleOp().Set(Gf.Vec3f(scale))
op_r.Set(float(yaw))
op_t.Set(Gf.Vec3d(0, 0, 0))
bbc.Clear()
rng = robot_range()
z_low = rng.GetMin()[2] if not rng.IsEmpty() else 0.0       # lowest point of the robot relative to its frame
if args.z is not None:
    z = args.z
else:
    # highest ground under the robot footprint so no wheel starts inside a bump
    half = 0.5 * float(max(size[0], size[1])) * (scale if scale != 1.0 else 1.0)
    pts = [(x + dx, y + dy) for dx in (-half, 0, half) for dy in (-half, 0, half)]
    z = max(ground(px, py) for px, py in pts) - z_low + args.clearance
op_t.Set(Gf.Vec3d(x, y, z))
log(f"robot {robot_usd} -> {args.prim} at x={x:.2f} y={y:.2f} z={z:.2f} yaw={yaw:.1f} deg")

graphs = [str(p.GetPath()) for p in Usd.PrimRange(robot) if p.GetTypeName() == "OmniGraph"]
log(f"robot OmniGraphs: {graphs if graphs else 'none (the robot will not talk to ROS 2)'}")

# world -> odom: the Odometry Publisher graph (Tools > Robotics > ROS 2 OmniGraphs) publishes it as identity, i.e. it
# puts "world" wherever the robot started. Pin it to the spawn pose instead, so TF "world" is the world's frame
# (the frame of nav/occupancy.yaml and nav/experiments.yaml).
for p in Usd.PrimRange(robot):
    if p.GetAttribute("node:type").Get() == "isaacsim.ros2.bridge.ROS2PublishRawTransformTree" and \
            p.GetAttribute("inputs:parentFrameId").Get() == "world" and p.GetAttribute("inputs:childFrameId").Get() == "odom":
        h = math.radians(yaw) / 2
        p.GetAttribute("inputs:translation").Set(Gf.Vec3d(x, y, z))
        p.GetAttribute("inputs:rotation").Set(Gf.Quatd(math.cos(h), 0, 0, math.sin(h)))
        log(f"world -> odom set to the spawn pose ({p.GetPath()})")

# ------------------------------------------------------------------ /clock
if not args.no_clock:
    og.Controller.edit(
        {"graph_path": "/World/ROS2Clock", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("Tick", "omni.graph.action.OnPlaybackTick"),
                ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            og.Controller.Keys.CONNECT: [
                ("Tick.outputs:tick", "Clock.inputs:execIn"),
                ("SimTime.outputs:simulationTime", "Clock.inputs:timeStamp"),
                ("Context.outputs:context", "Clock.inputs:context"),
            ],
        },
    )
    log("publishing /clock")

if args.save:
    stage.Export(os.path.abspath(args.save))
    log(f"saved composed stage to {os.path.abspath(args.save)}")

for _ in range(5):
    app.update()

import signal  # noqa: E402

_stop = {"flag": False}


def _on_signal(signum, _frame):
    log(f"signal {signum}: shutting down")
    _stop["flag"] = True


for _sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(_sig, _on_signal)      # also re-enables SIGINT if the parent started us with it ignored

tl = omni.timeline.get_timeline_interface()
if not args.no_play:
    tl.play()
    log("playing (Ctrl+C or close the window to stop)")
else:
    log("loaded; press Play to start")

try:
    while app.is_running() and not _stop["flag"]:
        app.update()
        if args.duration > 0 and tl.get_current_time() >= args.duration:
            break
except KeyboardInterrupt:
    pass
p = UsdGeom.Xformable(robot).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
log(f"final robot frame position ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})")
tl.stop()
app.close()
