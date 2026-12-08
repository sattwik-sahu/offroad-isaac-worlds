"""Convert easter-egg glTF/GLB models to USD with materials and skeletal animation kept.
Run: ~/isaacsim/python.sh tools/convert_glb.py <src_dir> <out_dir>
"""
import asyncio, os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
enable_extension("omni.kit.asset_converter")
for _ in range(5):
    app.update()
import omni.kit.asset_converter as ac  # noqa: E402


async def main(src, out):
    os.makedirs(out, exist_ok=True)
    for f in sorted(os.listdir(src)):
        if not f.endswith(".glb"):
            continue
        dst = os.path.join(out, f[:-4] + ".usd")
        ctx = ac.AssetConverterContext()
        ctx.ignore_animations = False
        ctx.ignore_camera = True
        ctx.ignore_light = True
        ctx.use_meter_as_world_unit = True
        ctx.embed_textures = True
        task = ac.get_instance().create_converter_task(os.path.join(src, f), dst, None, ctx)
        ok = await task.wait_until_finished()
        print(f, "OK" if ok else f"FAILED {task.get_error_message()}", flush=True)

t = asyncio.ensure_future(main(sys.argv[1], sys.argv[2]))
while not t.done():
    app.update()
app.close()
