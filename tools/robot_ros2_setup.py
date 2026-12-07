"""Make an imported wheeled robot "ROS 2 ready": sensors + ROS 2 OmniGraphs saved into a new robot USD.

    ~/isaacsim/python.sh tools/robot_ros2_setup.py robots/warthog/warthog.usd robots/warthog/warthog_ros.usda \
        [--ns ""] [--wheel-radius auto] [--track auto] [--no-camera] [--no-lidar] [--no-imu]

The input (e.g. the USD exported from "Import URDF from ROS 2 node") is not modified: the output is a small layer that
references it and adds, under the robot's root prim:

  Sensors   imu_link (IMU sensor), camera_link (RGB-D camera, looks along +x), lidar_link (RTX LiDAR)
  ROS2      OmniGraph action graph, ticking on play:
              sub  cmd_vel      geometry_msgs/Twist   -> differential controller -> wheel joint velocity targets
              pub  odom         nav_msgs/Odometry     (odom -> base frame) + the odom -> base TF
              pub  tf           tf2_msgs/TFMessage    (base frame -> links and sensors)
              pub  joint_states sensor_msgs/JointState
              pub  imu          sensor_msgs/Imu
              pub  camera/rgb, camera/depth, camera/camera_info
              pub  lidar/points sensor_msgs/PointCloud2
Every topic is relative, so --ns puts the robot in a namespace. Graph relationships point inside the robot prim,
so they follow the robot wherever it is referenced (e.g. /World/Robot by spawn_sim.py).

Wheel joints are found automatically: revolute joints whose child link name contains "wheel", split into left /
right by name (or by the sign of their y offset). Their drives are set to velocity control (stiffness 0).
"""
import argparse
import math
import os

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("robot_in")
ap.add_argument("robot_out")
ap.add_argument("--ns", default="", help="ROS 2 namespace for every topic of this robot")
ap.add_argument("--wheel-radius", type=float, default=None)
ap.add_argument("--track", type=float, default=None, help="distance between left and right wheels (m)")
ap.add_argument("--max-speed", type=float, default=2.0, help="m/s limit in the differential controller")
ap.add_argument("--wheel-damping", type=float, default=None, help="velocity-drive damping (default: keep if > 0)")
ap.add_argument("--wheel-max-force", type=float, default=None)
ap.add_argument("--cam-res", default="640x480")
ap.add_argument("--lidar-config", default="OS1:OS1_REV6_32ch10hz1024res",
                help="RTX LiDAR config[:variant] from isaacsim.sensors.experimental.rtx SUPPORTED_LIDAR_CONFIGS")
ap.add_argument("--no-camera", action="store_true")
ap.add_argument("--no-lidar", action="store_true")
ap.add_argument("--no-imu", action="store_true")
ap.add_argument("--disable-existing-graphs", action="store_true", help="deactivate OmniGraphs already in the robot")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

for e in ("isaacsim.ros2.bridge", "isaacsim.robot.wheeled_robots", "isaacsim.sensors.physics.nodes",
          "isaacsim.sensors.experimental.physics", "isaacsim.sensors.experimental.rtx"):
    enable_extension(e)
app.update()

import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.kit.commands  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402


def log(*a):
    print("[ros2-setup]", *a, flush=True)


src = os.path.abspath(args.robot_in)
out = os.path.abspath(args.robot_out)
os.makedirs(os.path.dirname(out), exist_ok=True)

# ------------------------------------------------------------------ wrapper layer: references the imported robot
src_stage = Usd.Stage.Open(src)
dp = src_stage.GetDefaultPrim()
root_name = dp.GetName()
mpu = UsdGeom.GetStageMetersPerUnit(src_stage)
up = UsdGeom.GetStageUpAxis(src_stage)
layer = Sdf.Layer.CreateNew(out)
st = Usd.Stage.Open(layer)
UsdGeom.SetStageMetersPerUnit(st, mpu)
UsdGeom.SetStageUpAxis(st, up)
UsdPhysics.SetStageKilogramsPerUnit(st, UsdPhysics.GetStageKilogramsPerUnit(src_stage))
root = st.DefinePrim(f"/{root_name}", dp.GetTypeName() or "Xform")
root.GetReferences().AddReference(os.path.relpath(src, os.path.dirname(out)))
st.SetDefaultPrim(root)
# Isaac Sim 6.x URDF/MJCF importers put the physics in a "Physics" variant set; pick PhysX if nothing is selected
vs = root.GetVariantSets()
if "Physics" in vs.GetNames():
    sel = vs.GetVariantSet("Physics")
    if not sel.GetVariantSelection():
        sel.SetVariantSelection("physx")
        print("[ros2-setup] selected the 'physx' variant of the importer's Physics variant set", flush=True)
layer.Save()

ctx = omni.usd.get_context()
ctx.open_stage(out)
while ctx.get_stage_loading_status()[2] > 0:
    app.update()
st = ctx.get_stage()
root = st.GetDefaultPrim()
R = str(root.GetPath())

if args.disable_existing_graphs:
    for p in Usd.PrimRange(root):
        if p.GetTypeName() == "OmniGraph":
            p.SetActive(False)
            log(f"deactivated existing graph {p.GetPath()}")

# ------------------------------------------------------------------ articulation, chassis, wheels
art = next((p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)), None)
if art is None:
    raise SystemExit("no ArticulationRootAPI in the robot; import it as a mobile robot (fix_base off)")
bodies = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
joints = [p for p in Usd.PrimRange(root) if p.IsA(UsdPhysics.RevoluteJoint)]


def body(j, k):
    t = UsdPhysics.Joint(j).GetBody1Rel().GetTargets() if k == 1 else UsdPhysics.Joint(j).GetBody0Rel().GetTargets()
    return st.GetPrimAtPath(t[0]) if t else None


wheel_j = [j for j in joints if body(j, 1) is not None and "wheel" in body(j, 1).GetName().lower()]
if not wheel_j:
    raise SystemExit(f"no wheel joints found (joints: {[j.GetName() for j in joints]})")
# chassis = the body most wheel joints hang from (walk up through bogies / diff units if needed)
parents = [body(j, 0) for j in wheel_j]
chassis = next((b for b in bodies if b.GetName() in ("base_link", "chassis_link")), None) or parents[0]
xfc = UsdGeom.XformCache()
cm = xfc.GetLocalToWorldTransform(chassis)
cinv = cm.GetInverse()


def local(p):
    return np.array(cinv.Transform(xfc.GetLocalToWorldTransform(p).ExtractTranslation()))


left, right = [], []
for j in wheel_j:
    n = body(j, 1).GetName().lower()
    y = local(body(j, 1))[1]
    (left if ("left" in n or (("right" not in n) and y > 0)) else right).append(j)
left.sort(key=lambda j: -local(body(j, 1))[0])          # front first
right.sort(key=lambda j: -local(body(j, 1))[0])
if not left or not right:
    raise SystemExit(f"could not split wheels into left/right: {[j.GetName() for j in wheel_j]}")

bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.guide])
wr = args.wheel_radius
if wr is None:
    sz = np.array(bbc.ComputeWorldBound(body(left[0], 1)).ComputeAlignedRange().GetSize())
    wr = float(np.sort(sz)[-1] / 2)                      # the two largest extents are the diameter
track = args.track or float(abs(np.mean([local(body(j, 1))[1] for j in left]) -
                                np.mean([local(body(j, 1))[1] for j in right])))
log(f"articulation {art.GetPath()}, chassis {chassis.GetPath()}")
log(f"left wheels {[j.GetName() for j in left]}, right wheels {[j.GetName() for j in right]}")
log(f"wheel radius {wr:.3f} m, track {track:.3f} m")

# velocity drives on the wheels
for j in wheel_j:
    d = UsdPhysics.DriveAPI.Apply(j, "angular")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr().Set(0.0)
    damp = d.GetDampingAttr().Get()
    if args.wheel_damping is not None or not damp:
        d.CreateDampingAttr().Set(float(args.wheel_damping or 1e4))
    if args.wheel_max_force is not None:
        d.CreateMaxForceAttr().Set(float(args.wheel_max_force))
    d.CreateTargetVelocityAttr().Set(0.0)

# ------------------------------------------------------------------ sensors (children of the chassis)
rob_rng = bbc.ComputeWorldBound(root).ComputeAlignedRange()
rmin, rmax = cinv.Transform(rob_rng.GetMin()), cinv.Transform(rob_rng.GetMax())
front_x, top_z = max(rmin[0], rmax[0]), max(rmin[2], rmax[2])
S = f"{chassis.GetPath()}"
sensor_prims = []

imu_path = f"{S}/imu_link"
if not args.no_imu:
    from isaacsim.sensors.experimental.physics import IMU
    IMU(imu_path, translations=[[0.0, 0.0, 0.0]], orientations=[[1.0, 0.0, 0.0, 0.0]])
    sensor_prims.append(imu_path)
    log(f"IMU {imu_path}")

cam_path = f"{S}/camera_link"
if not args.no_camera:
    cam = UsdGeom.Camera.Define(st, cam_path)
    cam.CreateFocalLengthAttr(18.0)
    w_px, h_px = (int(v) for v in args.cam_res.lower().split("x"))
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateVerticalApertureAttr(20.955 * h_px / w_px)           # square pixels
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 200.0))
    xf = UsdGeom.Xformable(cam)
    xf.AddTranslateOp().Set(Gf.Vec3d(float(front_x) - 0.05, 0.0, float(top_z) + 0.05))
    # camera looks down its -z with +y up; turn it to look along the robot's +x with +z up
    M = Gf.Matrix3d(0, -1, 0, 0, 0, 1, -1, 0, 0)
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(M.ExtractRotation().GetQuat())
    sensor_prims.append(cam_path)
    log(f"camera {cam_path} at x={front_x - 0.05:.2f} z={top_z + 0.05:.2f}")

lidar_path = f"{S}/lidar_link"
lidar_rp_prim = lidar_path
if not args.no_lidar:
    from isaacsim.sensors.experimental.rtx import Lidar
    z = float(top_z) + 0.12
    cfg, _, var = args.lidar_config.partition(":")
    try:
        lid = Lidar.create(path=lidar_path, config=cfg, variant=var or None, translations=[[0.0, 0.0, z]])
    except Exception as e:                                       # config not reachable (offline assets)
        log(f"LiDAR config {args.lidar_config} failed ({e}); using Example_Rotary")
        lid = Lidar.create(path=lidar_path, config="Example_Rotary", translations=[[0.0, 0.0, z]])
    lidar_rp_prim = lid.paths[0]          # the OmniLidar prim (may be nested under the vendor housing)
    sensor_prims.append(lidar_path)       # TF frame "lidar_link" = the mount
    # Unit mismatch guard. Kit's metrics assembler rescales a referenced sensor asset to the stage's metersPerUnit.
    # Some robot USDs declare metersPerUnit = 0.01 while their geometry is in metres (e.g. jackal_basic.usd): the
    # LiDAR (an 8.7 cm Ouster housing) then gets scale 100 and becomes an 8.7 m shell around the robot that blinds the
    # camera and the LiDAR itself. Compare the sensor with the chassis and undo such a scale.
    for _ in range(10):                                          # let the (remote) sensor reference compose
        app.update()
    _hb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=False)
    lid_size = max(_hb.ComputeWorldBound(st.GetPrimAtPath(lidar_path)).ComputeAlignedRange().GetSize())
    body = Gf.Range3d()
    for q in Usd.PrimRange(chassis, Usd.TraverseInstanceProxies()):
        if q.IsA(UsdGeom.Gprim) and not str(q.GetPath()).startswith(lidar_path):
            body.UnionWith(_hb.ComputeWorldBound(q).ComputeAlignedRange())
    body_size = max(body.GetSize()) if not body.IsEmpty() else 0.0
    if body_size > 0 and lid_size > body_size:
        lx = UsdGeom.Xformable(st.GetPrimAtPath(lidar_path))
        for op in lx.GetOrderedXformOps():
            if op.GetOpType() == UsdGeom.XformOp.TypeScale:
                old = op.Get()
                op.Set(type(old)(1.0, 1.0, 1.0))
                log(f"LiDAR was {lid_size:.2f} wide on a {body_size:.2f} chassis (unit rescale {tuple(round(v, 3) for v in old)}"
                    f" from a metersPerUnit mismatch) -> scale reset to 1")
    log(f"LiDAR {lidar_path} ({args.lidar_config}) at z={z:.2f}")

# ------------------------------------------------------------------ ROS 2 graph
G = f"{R}/ROS2"
ns = args.ns
K = og.Controller.Keys
nodes = [
    ("Tick", "omni.graph.action.OnPlaybackTick"),
    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
    ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
    # cmd_vel -> wheels
    ("CmdVel", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
    ("Lin", "omni.graph.nodes.BreakVector3"),
    ("Ang", "omni.graph.nodes.BreakVector3"),
    ("Diff", "isaacsim.robot.wheeled_robots.DifferentialController"),
    # odometry + tf + joint states
    ("Odom", "isaacsim.core.nodes.IsaacComputeOdometry"),
    ("PubOdom", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
    ("PubOdomTF", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
    ("PubTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
    ("PubJoints", "isaacsim.ros2.bridge.ROS2PublishJointState"),
]
base_frame = chassis.GetName()
values = [
    ("CmdVel.inputs:topicName", "cmd_vel"), ("CmdVel.inputs:nodeNamespace", ns),
    ("Diff.inputs:wheelRadius", wr), ("Diff.inputs:wheelDistance", track),
    ("Diff.inputs:maxLinearSpeed", args.max_speed), ("Diff.inputs:maxWheelSpeed", args.max_speed / wr * 1.5),
    ("PubOdom.inputs:topicName", "odom"), ("PubOdom.inputs:nodeNamespace", ns),
    ("PubOdom.inputs:odomFrameId", "odom"), ("PubOdom.inputs:chassisFrameId", base_frame),
    ("PubOdomTF.inputs:topicName", "tf"), ("PubOdomTF.inputs:nodeNamespace", ns),
    ("PubOdomTF.inputs:parentFrameId", "odom"), ("PubOdomTF.inputs:childFrameId", base_frame),
    ("PubTF.inputs:topicName", "tf"), ("PubTF.inputs:nodeNamespace", ns),
    ("PubJoints.inputs:topicName", "joint_states"), ("PubJoints.inputs:nodeNamespace", ns),
]
conns = [
    ("Tick.outputs:tick", "CmdVel.inputs:execIn"), ("Context.outputs:context", "CmdVel.inputs:context"),
    ("CmdVel.outputs:linearVelocity", "Lin.inputs:tuple"), ("CmdVel.outputs:angularVelocity", "Ang.inputs:tuple"),
    ("Tick.outputs:tick", "Diff.inputs:execIn"),
    ("Lin.outputs:x", "Diff.inputs:linearVelocity"), ("Ang.outputs:z", "Diff.inputs:angularVelocity"),
    ("Tick.outputs:tick", "Odom.inputs:execIn"),
    ("Odom.outputs:execOut", "PubOdom.inputs:execIn"), ("Context.outputs:context", "PubOdom.inputs:context"),
    ("SimTime.outputs:simulationTime", "PubOdom.inputs:timeStamp"),
    ("Odom.outputs:position", "PubOdom.inputs:position"), ("Odom.outputs:orientation", "PubOdom.inputs:orientation"),
    ("Odom.outputs:linearVelocity", "PubOdom.inputs:linearVelocity"),
    ("Odom.outputs:angularVelocity", "PubOdom.inputs:angularVelocity"),
    ("Odom.outputs:execOut", "PubOdomTF.inputs:execIn"), ("Context.outputs:context", "PubOdomTF.inputs:context"),
    ("SimTime.outputs:simulationTime", "PubOdomTF.inputs:timeStamp"),
    ("Odom.outputs:position", "PubOdomTF.inputs:translation"), ("Odom.outputs:orientation", "PubOdomTF.inputs:rotation"),
    ("Tick.outputs:tick", "PubTF.inputs:execIn"), ("Context.outputs:context", "PubTF.inputs:context"),
    ("SimTime.outputs:simulationTime", "PubTF.inputs:timeStamp"),
    ("Tick.outputs:tick", "PubJoints.inputs:execIn"), ("Context.outputs:context", "PubJoints.inputs:context"),
    ("SimTime.outputs:simulationTime", "PubJoints.inputs:timeStamp"),
]
# one articulation controller per (left, right) wheel pair: the differential controller outputs [left, right]
for k in range(max(len(left), len(right))):
    jl, jr = left[min(k, len(left) - 1)], right[min(k, len(right) - 1)]
    nodes.append((f"Wheels{k}", "isaacsim.core.nodes.IsaacArticulationController"))
    values.append((f"Wheels{k}.inputs:jointNames", [jl.GetName(), jr.GetName()]))
    conns += [("Tick.outputs:tick", f"Wheels{k}.inputs:execIn"),
              ("Diff.outputs:velocityCommand", f"Wheels{k}.inputs:velocityCommand")]
if not args.no_imu:
    nodes += [("ReadImu", "isaacsim.sensors.physics.IsaacReadIMU"), ("PubImu", "isaacsim.ros2.bridge.ROS2PublishImu")]
    values += [("PubImu.inputs:topicName", "imu"), ("PubImu.inputs:nodeNamespace", ns),
               ("PubImu.inputs:frameId", "imu_link")]
    conns += [("Tick.outputs:tick", "ReadImu.inputs:execIn"), ("ReadImu.outputs:execOut", "PubImu.inputs:execIn"),
              ("Context.outputs:context", "PubImu.inputs:context"),
              ("SimTime.outputs:simulationTime", "PubImu.inputs:timeStamp"),
              ("ReadImu.outputs:orientation", "PubImu.inputs:orientation"),
              ("ReadImu.outputs:linAcc", "PubImu.inputs:linearAcceleration"),
              ("ReadImu.outputs:angVel", "PubImu.inputs:angularVelocity")]
if not args.no_camera:
    w, h = (int(v) for v in args.cam_res.lower().split("x"))
    nodes += [("CamRP", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
              ("CamRGB", "isaacsim.ros2.bridge.ROS2CameraHelper"),
              ("CamDepth", "isaacsim.ros2.bridge.ROS2CameraHelper"),
              ("CamInfo", "isaacsim.ros2.bridge.ROS2CameraInfoHelper")]
    values += [("CamRP.inputs:width", w), ("CamRP.inputs:height", h),
               ("CamRGB.inputs:topicName", "camera/rgb"), ("CamRGB.inputs:type", "rgb"),
               ("CamRGB.inputs:frameId", "camera_link"), ("CamRGB.inputs:nodeNamespace", ns),
               ("CamDepth.inputs:topicName", "camera/depth"), ("CamDepth.inputs:type", "depth"),
               ("CamDepth.inputs:frameId", "camera_link"), ("CamDepth.inputs:nodeNamespace", ns),
               ("CamInfo.inputs:topicName", "camera/camera_info"), ("CamInfo.inputs:frameId", "camera_link"),
               ("CamInfo.inputs:nodeNamespace", ns)]
    conns += [("Tick.outputs:tick", "CamRP.inputs:execIn")]
    for n in ("CamRGB", "CamDepth", "CamInfo"):
        conns += [("CamRP.outputs:execOut", f"{n}.inputs:execIn"),
                  ("CamRP.outputs:renderProductPath", f"{n}.inputs:renderProductPath"),
                  ("Context.outputs:context", f"{n}.inputs:context")]
if not args.no_lidar:
    nodes += [("LidarRP", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
              ("LidarPC", "isaacsim.ros2.bridge.ROS2RtxLidarHelper")]
    values += [("LidarRP.inputs:width", 1), ("LidarRP.inputs:height", 1),
               ("LidarPC.inputs:topicName", "lidar/points"), ("LidarPC.inputs:type", "point_cloud"),
               ("LidarPC.inputs:frameId", "lidar_link"), ("LidarPC.inputs:nodeNamespace", ns)]
    conns += [("Tick.outputs:tick", "LidarRP.inputs:execIn"),
              ("LidarRP.outputs:execOut", "LidarPC.inputs:execIn"),
              ("LidarRP.outputs:renderProductPath", "LidarPC.inputs:renderProductPath"),
              ("Context.outputs:context", "LidarPC.inputs:context")]

og.Controller.edit({"graph_path": G, "evaluator_name": "execution"},
                   {K.CREATE_NODES: nodes, K.SET_VALUES: values, K.CONNECT: conns})


def rel(node, attr, targets):
    st.GetPrimAtPath(f"{G}/{node}").GetRelationship(f"inputs:{attr}").SetTargets([Sdf.Path(t) for t in targets])


for k in range(max(len(left), len(right))):
    rel(f"Wheels{k}", "targetPrim", [str(art.GetPath())])
rel("Odom", "chassisPrim", [str(chassis.GetPath())])
rel("PubTF", "parentPrim", [str(chassis.GetPath())])
rel("PubTF", "targetPrims", [str(b.GetPath()) for b in bodies if b != chassis] + sensor_prims)
rel("PubJoints", "targetPrim", [str(art.GetPath())])
if not args.no_imu:
    rel("ReadImu", "imuPrim", [imu_path])
if not args.no_camera:
    rel("CamRP", "cameraPrim", [cam_path])
if not args.no_lidar:
    rel("LidarRP", "cameraPrim", [lidar_rp_prim])

# remember what was set up (read by docs / smoke tests)
root.SetCustomDataByKey("offroad:ros2", {
    "namespace": ns, "cmd_vel": "cmd_vel", "odom": "odom", "base_frame": base_frame,
    "wheel_radius": float(wr), "track": float(track),
    "topics": ["cmd_vel", "odom", "tf", "joint_states"] + ([] if args.no_imu else ["imu"])
    + ([] if args.no_camera else ["camera/rgb", "camera/depth", "camera/camera_info"])
    + ([] if args.no_lidar else ["lidar/points"]),
})
st.GetRootLayer().Save()
log(f"saved {out}")
app.close()
