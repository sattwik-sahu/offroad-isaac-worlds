"""Headless RTX (RT2) captures of a stage from a list of camera views; optional FPS benchmark.

Run:  ~/isaacsim/python.sh tools/render_views.py --stage <usd> --views <views.json> --out <dir>
            [--width 1280 --height 720 --settle 120] [--bench-seconds 0] [--lidar]
views.json: [{"name": "spawn", "eye": [x,y,z], "target": [x,y,z], "focal": 18}, ...]
If --bench-seconds > 0, the first view's camera flies along all views in sequence while frame times are
recorded (camera render product + optional RTX LiDAR), and stats are written to <out>/bench.json.
"""
import argparse
import json
import os
import time

ap = argparse.ArgumentParser()
ap.add_argument("--stage", required=True)
ap.add_argument("--views", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--width", type=int, default=1280)
ap.add_argument("--height", type=int, default=720)
ap.add_argument("--settle", type=int, default=120)
ap.add_argument("--bench-seconds", type=float, default=0.0)
ap.add_argument("--lidar", action="store_true")
ap.add_argument("--play", action="store_true", help="play the timeline (physics + time samples) during bench")
ap.add_argument("--no-viewport", action="store_true", help="disable the hidden default viewport render (headless SDG practice)")
ap.add_argument("--rtx", action="append", default=[], help="extra carb setting key=json_value")
ap.add_argument("--no-eggs", action="store_true", help="deactivate /World/EasterEggs (optional private layer)")
ap.add_argument("--only", default="", help="comma-separated view names to render (default: all)")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "width": args.width, "height": args.height,
                     "renderer": "RayTracedLighting"})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Usd, UsdGeom  # noqa: E402

os.makedirs(args.out, exist_ok=True)
t0 = time.time()
omni.usd.get_context().open_stage(os.path.abspath(args.stage))
stage = omni.usd.get_context().get_stage()
if args.no_eggs and stage.GetPrimAtPath("/World/EasterEggs"):
    stage.GetPrimAtPath("/World/EasterEggs").SetActive(False)
while omni.usd.get_context().get_stage_loading_status()[2] > 0:
    app.update()
load_s = time.time() - t0
print(f"[render_views] stage loaded in {load_s:.1f}s", flush=True)

# apply stage render settings stored in customLayerData (Kit applies them on open, re-apply for safety)
s = carb.settings.get_settings()
s.set("/rtx/post/aa/op", 3)  # DLSS
s.set("/rtx/post/dlss/execMode", 1)  # balanced
s.set("/app/asyncRendering", False)
for kv in args.rtx:
    k, v = kv.split("=", 1)
    s.set(k, json.loads(v))
    print("[render_views] set", k, v, flush=True)
# re-apply render settings stored in the root layer (Kit also does this on open)
rs = stage.GetRootLayer().customLayerData.get("renderSettings", {})
for k, v in rs.items():
    key = "/" + k.replace(":", "/")
    s.set(key, list(v) if hasattr(v, "__len__") and not isinstance(v, str) else v)
print(f"[render_views] applied {len(rs)} render settings", flush=True)
for kv in args.rtx:  # CLI overrides win over stage settings
    k, v = kv.split("=", 1)
    s.set(k, json.loads(v))

views = json.load(open(args.views))
if args.only:
    keep = set(args.only.split(","))
    views = [v for v in views if v["name"] in keep]
for pp in filter(None, os.environ.get("OFFROAD_BBOX_PRIMS", "").split(",")):
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    r = bc.ComputeWorldBound(stage.GetPrimAtPath(pp)).ComputeAlignedRange()
    vp = stage.GetPrimAtPath(pp + "/Visual")
    ops = UsdGeom.Xformable(vp).GetXformOpOrderAttr().Get() if vp else None
    print(f"[render_views] BBOX {pp} size={r.GetMax() - r.GetMin()} visual_ops={ops}", flush=True)


def look_at(eye, target):
    eye, target = Gf.Vec3d(*eye), Gf.Vec3d(*target)
    m = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1))
    return m.GetInverse()


if args.no_viewport:
    from omni.kit.viewport.utility import get_active_viewport
    _vp = get_active_viewport()
    if _vp is not None:
        _vp.updates_enabled = False
        print("[render_views] default viewport updates disabled", flush=True)
cam = UsdGeom.Camera.Define(stage, "/Render/Cam")
cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 2000.0))
xf = UsdGeom.Xformable(cam.GetPrim())
xf.ClearXformOpOrder()
mop = xf.AddTransformOp()
rp = rep.create.render_product("/Render/Cam", (args.width, args.height))
rgb = rep.AnnotatorRegistry.get_annotator("rgb")
rgb.attach([rp])

for i, v in enumerate(views):
    mop.Set(look_at(v["eye"], v["target"]))
    cam.GetFocalLengthAttr().Set(v.get("focal", 18.0))
    if "time" in v:  # seconds on the timeline (animated characters)
        omni.timeline.get_timeline_interface().set_current_time(float(v["time"]))
    for _ in range(args.settle if i == 0 else max(40, args.settle // 3)):
        app.update()
    rep.orchestrator.step(rt_subframes=4)
    img = rgb.get_data()
    for _ in range(20):  # the first frame can come back empty while the renderer is still warming up
        if np.asarray(img).ndim == 3:
            break
        rep.orchestrator.step(rt_subframes=4)
        img = rgb.get_data()
    Image.fromarray(np.asarray(img)[:, :, :3]).save(os.path.join(args.out, f"{v['name']}.jpg"), quality=90)
    print(f"[render_views] saved {v['name']}", flush=True)

if args.bench_seconds > 0:
    lidar_rp = None
    if args.lidar:
        import omni.kit.commands
        _, lidar = omni.kit.commands.execute("IsaacSensorCreateRtxLidar", path="/Render/Lidar", parent=None,
                                             config="OS1_REV6_128ch10hz1024res",
                                             translation=Gf.Vec3d(0, 0, 0), orientation=Gf.Quatd(1, 0, 0, 0))
        lidar_rp = rep.create.render_product(lidar.GetPath(), [1, 1], name="lidar")
        pc = rep.AnnotatorRegistry.get_annotator("IsaacExtractRTXSensorPointCloudNoAccumulator")
        pc.attach([lidar_rp])
        lprim = lidar if isinstance(lidar, Usd.Prim) else stage.GetPrimAtPath(str(lidar.GetPath()))
        print("[render_views] lidar prim", lprim.GetPath(), flush=True)
        lidar_tr = lprim.GetAttribute("xformOp:translate")
        if not lidar_tr:
            lidar_tr = UsdGeom.Xformable(lprim).AddTranslateOp()
    tl = omni.timeline.get_timeline_interface()
    if args.play:
        tl.play()
    # fly along the views, interpolating eye/target
    path = [(np.array(v["eye"], float), np.array(v["target"], float)) for v in views]
    frame_t = []
    tb = time.time()
    n = 0
    while time.time() - tb < args.bench_seconds:
        u = (time.time() - tb) / args.bench_seconds * (len(path) - 1)
        k = min(int(u), len(path) - 2)
        a = u - k
        e = path[k][0] * (1 - a) + path[k + 1][0] * a
        t = path[k][1] * (1 - a) + path[k + 1][1] * a
        mop.Set(look_at(e.tolist(), t.tolist()))
        if lidar_rp is not None:
            lidar_tr.Set(Gf.Vec3d(*e.tolist()))
        ts = time.perf_counter()
        app.update()
        frame_t.append(time.perf_counter() - ts)
        n += 1
    tl.stop()
    ft = np.array(frame_t[10:]) if len(frame_t) > 20 else np.array(frame_t)
    stats = dict(frames=n, mean_fps=float(1.0 / ft.mean()), p5_fps=float(1.0 / np.percentile(ft, 95)),
                 mean_ms=float(ft.mean() * 1e3), p95_ms=float(np.percentile(ft, 95) * 1e3),
                 resolution=[args.width, args.height], lidar=bool(args.lidar), load_seconds=load_s)
    json.dump(stats, open(os.path.join(args.out, "bench.json"), "w"), indent=1)
    print("[render_views] BENCH", json.dumps(stats), flush=True)

app.close()
