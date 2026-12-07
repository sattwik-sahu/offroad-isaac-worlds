"""Stage 1c: decimate normalized geometry layers to per-class triangle budgets (Scene Optimizer, in Kit).

Run:  ~/isaacsim/python.sh tools/decimate_assets.py
Reads assets/catalog/normalized.json, writes decimated meshes in place, updates catalog tris.
"""
import json
import os

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("omni.scene.optimizer.core")
for _ in range(5):
    app.update()
import numpy as np  # noqa: E402
import omni.kit.commands  # noqa: E402
import omni.scene.optimizer.core as soc  # noqa: E402,F401
from pxr import Usd, UsdGeom, UsdUtils  # noqa: E402
from usd_optimize.impl.core import ExecutionContext  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
CAT = f"{ROOT}/assets/catalog/normalized.json"


def budget(info):
    size = max(info["size"])
    c = info["cat"]
    if c in ("rocks_ms", "rocks_ph"):
        return 2500 if size < 0.5 else (8000 if size < 2.0 else 20000)
    if c == "wood":
        return 15000
    if c == "roots":
        return 12000 if size > 1.0 else 4000
    if c == "branches":
        return 3000
    return 30000  # plants: keep


def tri_count(stage):
    t = 0
    for p in stage.Traverse():
        if p.IsA(UsdGeom.Mesh):
            c = np.asarray(UsdGeom.Mesh(p).GetFaceVertexCountsAttr().Get())
            t += int(np.maximum(c - 2, 0).sum())
    return t


cat = json.load(open(CAT))
for name, info in sorted(cat.items()):
    b = budget(info)
    if info["tris"] <= b * 1.1:
        continue
    path = os.path.join(ROOT, info["file"])
    stage = Usd.Stage.Open(path)
    before = tri_count(stage)
    ctx = ExecutionContext()
    ctx.usdStageId = UsdUtils.StageCache.Get().Insert(stage).ToLongInt()
    pct = max(1.0, min(100.0, 100.0 * b / before))
    omni.kit.commands.execute("SceneOptimizerOperation", operation="decimateMeshes",
                              args={"paths": [], "reductionFactor": pct, "maxMeanError": 0.0,
                                    "guideDecimation": 0, "pinBoundaries": True}, context=ctx)
    after = tri_count(stage)
    stage.GetRootLayer().Save()
    UsdUtils.StageCache.Get().Erase(stage)
    info["tris_src"] = info.get("tris_src", before)
    info["tris"] = after
    print(f"{name:34s} {before:>7} -> {after:>6} (budget {b})", flush=True)
json.dump(cat, open(CAT, "w"), indent=1)
app.close()
