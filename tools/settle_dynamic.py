"""Pre-settle the dynamic bodies of a world with PhysX and bake the rest poses into debris_dynamic.usda.

Run: ~/isaacsim/python.sh tools/settle_dynamic.py worlds/<name> [--seconds 6]

Bodies are authored slightly above the ground by generate_world.py; here they fall, collide with the terrain,
static obstacles and each other, and come to rest. The resulting world transforms are written back (translate +
orient, scale untouched), so at t=0 of any experiment everything is already resting. Bodies that fell through the
terrain or left the map are reported and removed (deactivated) instead of being kept.
"""
import argparse
import json
import os
import sys

ap = argparse.ArgumentParser()
ap.add_argument("world")
ap.add_argument("--seconds", type=float, default=6.0)
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom  # noqa: E402

wdir = os.path.abspath(args.world)
name = os.path.basename(wdir)
s = carb.settings.get_settings()
s.set("/physics/updateToUsd", True)
s.set("/physics/updateVelocitiesToUsd", False)
s.set("/physics/fabricEnabled", False)
omni.usd.get_context().open_stage(f"{wdir}/{name}.usda")
for _ in range(30):
    app.update()
stage = omni.usd.get_context().get_stage()
# simulation writes go to the session layer, never to the world's files
stage.SetEditTarget(stage.GetSessionLayer())

bodies = [p for p in stage.Traverse() if p.GetPath().pathString.startswith("/World/Debris/")
          and p.GetPath().pathElementCount == 4]
init = {p.GetPath(): np.array(UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0).ExtractTranslation())
        for p in bodies}
print(f"[settle] {len(bodies)} dynamic bodies", flush=True)

px = omni.physx.get_physx_interface()
px.start_simulation()
dt = 1.0 / 60.0
nsteps = int(args.seconds / dt)
for i in range(nsteps):
    px.update_simulation(dt, i * dt)
    px.update_transformations(False, True, True, False)
app.update()

meta = json.load(open(f"{wdir}/nav/metadata.json"))
half = meta["size_m"] / 2
H = np.load(f"{wdir}/nav/heightmap.npy")
res = meta["terrain"]["res_m"]


def hz(x, y):
    i = int(np.clip(round((x + half) / res), 0, H.shape[1] - 1))
    j = int(np.clip(round((y + half) / res), 0, H.shape[0] - 1))
    return float(H[j, i])


lay = Sdf.Layer.FindOrOpen(f"{wdir}/debris_dynamic.usda")
moved, lost = [], []
for p in bodies:
    m = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    t = m.ExtractTranslation()
    rot = m.RemoveScaleShear().ExtractRotationQuat()
    spec = lay.GetPrimAtPath(p.GetPath())
    if abs(t[0]) > half or abs(t[1]) > half or t[2] < hz(t[0], t[1]) - 0.5:
        lost.append(str(p.GetPath()))
        spec.active = False
        continue
    moved.append(float(np.linalg.norm(np.array(t) - init[p.GetPath()])))
    spec.attributes["xformOp:translate"].default = Gf.Vec3d(t)
    spec.attributes["xformOp:orient"].default = Gf.Quatf(float(rot.GetReal()), Gf.Vec3f(*rot.GetImaginary()))
lay.customLayerData = dict(lay.customLayerData, settled_seconds=float(args.seconds))
lay.Save()
px.reset_simulation()
mv = np.array(moved) if moved else np.zeros(1)
print(f"[settle] baked {len(moved)} bodies, removed {len(lost)} (fell through/out); "
      f"displacement mean {mv.mean():.2f} m, p95 {np.percentile(mv, 95):.2f} m, max {mv.max():.2f} m", flush=True)
mf = f"{wdir}/nav/metadata.json"
meta["settle"] = dict(bodies=len(moved), removed=lost, mean_drop_m=float(mv.mean()), max_drop_m=float(mv.max()))
json.dump(meta, open(mf, "w"), indent=1)
app.close()
sys.exit(0)
