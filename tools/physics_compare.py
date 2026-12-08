"""Same world, same robot, same command - once with PhysX, once with Newton: does it load, does the robot rest on and
drive over the terrain mesh, how fast does it step?

    $ISAAC_SIM_PATH/python.sh tools/physics_compare.py worlds/w2_woodland_dry \
        --robot robots/jackal/usd/jackal/jackal_ros.usda --engine newton --solver mujoco [--damping 100] [--start s1]

Results and what Newton needed: docs/reference/newton.md.

The robot's ROS 2 graphs (and with them its RTX sensors) are switched off, so the timing is physics + the base
update of the app. Wheels are driven through the engine-neutral articulation API (isaacsim.core.experimental).
Prints one JSON line starting with RESULT.
"""
import argparse
import json
import math
import os
import time

ap = argparse.ArgumentParser()
ap.add_argument("world")
ap.add_argument("--robot", required=True)
ap.add_argument("--engine", choices=["physx", "newton"], default="physx")
ap.add_argument("--start", default="s1")
ap.add_argument("--seconds", type=float, default=8.0)
ap.add_argument("--speed", type=float, default=1.0)
ap.add_argument("--wheel-radius", type=float, default=0.098)
ap.add_argument("--no-eggs", action="store_true")
ap.add_argument("--flat", action="store_true", help="robot on a flat ground plane instead of the world terrain")
ap.add_argument("--solver", choices=["default", "mujoco", "xpbd"], default="default", help="Newton solver")
ap.add_argument("--hz", type=float, default=0, help="Newton physics frequency (0 = Newton default, 600 Hz)")
ap.add_argument("--substeps", type=int, default=0, help="Newton substeps per physics step (0 = Newton default)")
ap.add_argument("--damping", type=float, default=None, help="override the wheel drives' damping (velocity gain)")
ap.add_argument("--max-force", type=float, default=None, help="override the wheel drives' max force/torque (importer default: inf)")
ap.add_argument("--off", nargs="*", default=[], help="world prims to deactivate (e.g. /World/Debris), to bisect problems")
a = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})
import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
import yaml  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402

if a.engine == "newton":
    enable_extension("isaacsim.physics.newton")
    enable_extension("isaacsim.physics.newton.tensors")   # tensor views (Articulation API) on Newton
    for _ in range(5):
        app.update()
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402

W = os.path.abspath(a.world.rstrip("/"))
NAME = os.path.basename(W)
Hm = np.load(f"{W}/nav/heightmap.npy")
meta = json.load(open(f"{W}/nav/metadata.json"))
HALF = meta["size_m"] / 2
RES = meta["terrain"].get("res_m", 0.25)


def ground(x, y):
    if a.flat:
        return 0.0
    fx, fy = (x + HALF) / RES, (y + HALF) / RES
    i, j = int(np.clip(math.floor(fx), 0, Hm.shape[1] - 2)), int(np.clip(math.floor(fy), 0, Hm.shape[0] - 2))
    ax, ay = fx - i, fy - j
    return float((Hm[j, i] * (1 - ax) + Hm[j, i + 1] * ax) * (1 - ay) + (Hm[j + 1, i] * (1 - ax) + Hm[j + 1, i + 1] * ax) * ay)


out = dict(world="flat" if a.flat else NAME, engine=a.engine, off=a.off)
t_load = time.time()
ctx = omni.usd.get_context()
if a.flat:
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.DefinePrim("/World", "Xform")
    UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    g = UsdGeom.Cube.Define(stage, "/World/Ground")
    g.GetSizeAttr().Set(1.0)
    UsdGeom.Xformable(g).AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.5))
    UsdGeom.Xformable(g).AddScaleOp().Set(Gf.Vec3f(200, 200, 1))
    UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    NAME = "flat"
else:
    ctx.open_stage(f"{W}/{NAME}.usda")
    while ctx.get_stage_loading_status()[2] > 0:
        app.update()
    stage = ctx.get_stage()
for path in a.off:
    if stage.GetPrimAtPath(path):
        stage.GetPrimAtPath(path).SetActive(False)
if a.no_eggs and stage.GetPrimAtPath("/World/EasterEggs"):
    stage.GetPrimAtPath("/World/EasterEggs").SetActive(False)
p = yaml.safe_load(open(f"{W}/nav/experiments.yaml"))["points"][a.start]
robot = stage.DefinePrim("/World/Robot", "Xform")
robot.GetReferences().AddReference(os.path.abspath(a.robot))
xf = UsdGeom.Xformable(robot)
xf.ClearXformOpOrder()
px, py, yaw = (0.0, 0.0, 0.0) if a.flat else (p["x"], p["y"], float(p["yaw_deg"]))
xf.AddTranslateOp().Set(Gf.Vec3d(px, py, ground(px, py) + 0.15))
xf.AddRotateZOp().Set(yaw)
for q in Usd.PrimRange(robot):
    if q.GetTypeName() == "OmniGraph":
        q.SetActive(False)
for q in Usd.PrimRange(robot):
    if q.HasAPI(UsdPhysics.DriveAPI, "angular"):
        d = UsdPhysics.DriveAPI(q, "angular")
        if a.damping is not None:
            d.GetDampingAttr().Set(a.damping)
        if a.max_force is not None:
            d.GetMaxForceAttr().Set(a.max_force)
        out.update(damping=d.GetDampingAttr().Get(), max_force=d.GetMaxForceAttr().Get())
for _ in range(10):
    app.update()
root = next(q for q in Usd.PrimRange(robot) if q.HasAPI(UsdPhysics.ArticulationRootAPI))
out["switch_ok"] = bool(SimulationManager.switch_physics_engine(a.engine))
if a.engine == "newton" and (a.solver != "default" or a.substeps or a.hz):
    import isaacsim.physics.newton as nt
    cfg = nt.get_newton_config() or nt.NewtonConfig()
    if a.solver == "mujoco":
        cfg.solver_cfg = nt.MuJoCoSolverConfig()
    elif a.solver == "xpbd":
        cfg.solver_cfg = nt.XPBDSolverConfig()
    if a.substeps:
        cfg.num_substeps = a.substeps
    if a.hz:
        cfg.physics_frequency = a.hz
    nt.configure_newton(cfg)
    out.update(substeps=a.substeps or cfg.num_substeps)
if a.engine == "newton":
    import isaacsim.physics.newton as nt
    c = nt.get_newton_config()
    out["solver"] = getattr(getattr(c, "solver_cfg", None), "solver_type", "?") if c else "?"
    out["physics_hz"] = getattr(c, "physics_frequency", None) if c else None
out["active_engine"] = SimulationManager.get_active_physics_engine() if hasattr(SimulationManager, "get_active_physics_engine") else a.engine
tl = omni.timeline.get_timeline_interface()
tl.play()
t0 = time.time()
app.update()
out["first_step_s"] = round(time.time() - t0, 2)
out["load_s"] = round(time.time() - t_load, 1)

from isaacsim.core.experimental.prims import Articulation  # noqa: E402

art = Articulation(str(root.GetPath()))
names = list(art.dof_names)
wheel = [i for i, n in enumerate(names) if "wheel" in n.lower()]
out["dofs"] = names


def base_pose():
    pos, quat = art.get_world_poses()
    pos = np.asarray(pos.numpy() if hasattr(pos, "numpy") else pos).reshape(-1, 3)[0]
    q = np.asarray(quat.numpy() if hasattr(quat, "numpy") else quat).reshape(-1, 4)[0]   # w x y z
    w_, x_, y_, z_ = q
    pitch = math.degrees(math.asin(np.clip(2 * (w_ * y_ - z_ * x_), -1, 1)))
    return pos, pitch


for _ in range(90):                       # settle 1.5 s
    app.update()
p0, _ = base_pose()
out["settled_clearance_m"] = round(float(p0[2] - ground(p0[0], p0[1])), 3)
w = a.speed / a.wheel_radius
targets = np.zeros((1, len(names)), np.float32)
targets[0, wheel] = w
steps = int(a.seconds * 60)
z_err, pitches, dt = [], [], []
pp_last = p0
nan_step = None
for k in range(steps):
    art.set_dof_velocity_targets(targets)
    t = time.time()
    app.update()
    dt.append(time.time() - t)
    pp, pitch = base_pose()
    if not np.isfinite(pp).all():
        nan_step = k
        break
    z_err.append(float(pp[2] - ground(pp[0], pp[1])))
    pitches.append(pitch)
    pp_last = pp
p1, _ = base_pose()
if nan_step is not None:
    p1 = pp_last
tl.stop()
dist = float(np.linalg.norm((p1 - p0)[:2]))
out.update(distance_m=round(dist, 2), commanded_m=round(a.speed * a.seconds, 2),
           clearance_mean_m=round(float(np.mean(z_err)), 3), clearance_std_m=round(float(np.std(z_err)), 3),
           clearance_min_m=round(float(np.min(z_err)), 3), pitch_range_deg=round(float(np.ptp(pitches)), 1),
           ms_per_update=round(1000 * float(np.median(dt)), 2), fell_through=bool(min(z_err) < -0.3),
           nan=nan_step is not None, nan_after_s=None if nan_step is None else round(nan_step / 60, 2))
print("RESULT " + json.dumps(out), flush=True)
app.close()
