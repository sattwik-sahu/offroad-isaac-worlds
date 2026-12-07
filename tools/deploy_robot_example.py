"""Minimal example: load an off-road world and deploy robots at its spawn region (also used as a smoke test).

Run: ~/isaacsim/python.sh tools/deploy_robot_example.py worlds/w2_woodland_dry/w2_woodland_dry.usda \
        --robot /path/to/jackal_basic.usd [--robot other.usd] [--seconds 5]

What it does (the recommended pattern):
  1. open the world's ROOT file as the stage (keeps its physics scene, lighting, render settings, time codes)
  2. reference each robot under /World/Robots/<name>, placed inside the spawn area (/World/Nav/Spawn)
  3. play physics and report where each robot ends up
Robots must NOT bring their own PhysicsScene or ground plane: the world provides both.
"""
import argparse
import math
import os

ap = argparse.ArgumentParser()
ap.add_argument("world")
ap.add_argument("--robot", action="append", required=True)
ap.add_argument("--seconds", type=float, default=5.0)
ap.add_argument("--gui", action="store_true")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": not args.gui})

import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402

ctx = omni.usd.get_context()
ctx.open_stage(os.path.abspath(args.world))
for _ in range(20):
    app.update()
stage = ctx.get_stage()

# ------------------------------------------------------------------ spawn poses from the world's nav markers
spawn = stage.GetPrimAtPath("/World/Nav/Spawn")
sm = UsdGeom.Xformable(spawn).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
sp = sm.ExtractTranslation()
yaw = math.degrees(math.atan2(sm[0][1], sm[0][0]))
area = spawn.GetCustomDataByKey("offroad:spawn_area_m") or 10.0
print(f"[deploy] spawn centre {tuple(round(v, 2) for v in sp)}, yaw {yaw:.0f} deg, area {area} m", flush=True)

robots = []
for k, path in enumerate(args.robot):
    name = os.path.splitext(os.path.basename(path))[0]
    prim = stage.DefinePrim(f"/World/Robots/{name}_{k}", "Xform")
    prim.GetReferences().AddReference(os.path.abspath(path))
    # line robots up side by side inside the spawn square, 0.3 m above the ground
    off = (k - (len(args.robot) - 1) / 2) * 2.0
    a = math.radians(yaw)
    x, y = sp[0] - off * math.sin(a), sp[1] + off * math.cos(a)
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, sp[2] + 0.3))
    xf.AddRotateZOp().Set(yaw)
    robots.append(prim)
for _ in range(10):
    app.update()


def report(tag):
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    for r in robots:
        rng = bc.ComputeWorldBound(r).ComputeAlignedRange()
        size = rng.GetMax() - rng.GetMin()
        print(f"[deploy] {tag:6s} {r.GetPath()}: bbox min z {rng.GetMin()[2]:.3f}, size "
              f"{size[0]:.2f} x {size[1]:.2f} x {size[2]:.2f} m", flush=True)


report("before")
tl = omni.timeline.get_timeline_interface()
tl.play()
n = int(args.seconds * 60)
for _ in range(n):
    app.update()
report("after")
ground = sp[2]
print(f"[deploy] ground height at spawn centre: {ground:.3f} m", flush=True)
if args.gui:
    while app.is_running():
        app.update()
tl.stop()
app.close()
