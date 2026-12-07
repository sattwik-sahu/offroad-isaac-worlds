"""Stage 1a: FBX -> raw USD using Kit's omni.kit.asset_converter (headless).

Materials are ignored here; clean materials are rebuilt in normalize_assets.py.
Run:  ~/isaacsim/python.sh tools/convert_fbx.py <src_root> <out_root>
Every <src_root>/**/<name>.fbx becomes <out_root>/<rel_dir>/<name>.usd (skips existing).
"""
import asyncio
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.kit.app  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("omni.kit.asset_converter")
for _ in range(5):
    app.update()
import omni.kit.asset_converter as ac  # noqa: E402


async def convert(src, dst):
    ctx = ac.AssetConverterContext()
    ctx.ignore_materials = True
    ctx.ignore_animations = True
    ctx.ignore_camera = True
    ctx.ignore_light = True
    ctx.use_meter_as_world_unit = False  # keep source units; normalize step bakes scale
    ctx.merge_all_meshes = False
    task = ac.get_instance().create_converter_task(src, dst, None, ctx)
    ok = await task.wait_until_finished()
    if not ok:
        print("FAILED", src, task.get_status(), task.get_error_message(), flush=True)
    return ok


async def main(src_root, out_root):
    jobs = []
    for d, _, files in os.walk(src_root):
        for f in files:
            if f.lower().endswith(".fbx"):
                rel = os.path.relpath(d, src_root)
                dst = os.path.join(out_root, rel, f[:-4] + ".usd")
                if not os.path.exists(dst):
                    jobs.append((os.path.join(d, f), dst))
    print(f"{len(jobs)} FBX to convert", flush=True)
    n_ok = 0
    for i, (s, t) in enumerate(sorted(jobs)):
        os.makedirs(os.path.dirname(t), exist_ok=True)
        n_ok += await convert(s, t)
        if i % 10 == 0:
            print(f"  {i+1}/{len(jobs)} {os.path.basename(s)}", flush=True)
    print(f"converted {n_ok}/{len(jobs)}", flush=True)


task = asyncio.ensure_future(main(sys.argv[1], sys.argv[2]))
while not task.done():
    app.update()
task.result()
app.close()
