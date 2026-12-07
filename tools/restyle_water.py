"""Re-author the water/ice material of already generated worlds (no regeneration / re-settling needed).

Run: source tools/usd_env.sh; kpy tools/restyle_water.py <world> [<world> ...]
"""
import os
import sys

import yaml
from pxr import Usd, UsdGeom, UsdShade

sys.path.insert(0, os.path.dirname(__file__))
from generate_world import ROOT, author_water_material  # noqa: E402
from water import Water  # noqa: E402

for w in sys.argv[1:]:
    path = f"{ROOT}/worlds/{w}/water.usda"
    cfg = yaml.safe_load(open(f"{ROOT}/configs/{w}.yaml"))["water"]
    st = Usd.Stage.Open(path)
    frozen = bool(cfg.get("frozen", False))
    mat = author_water_material(st, path, cfg, frozen, Water.textures(f"{ROOT}/assets/textures/water"))
    n = 0
    for p in st.Traverse():
        if p.IsA(UsdGeom.Mesh):
            UsdShade.MaterialBindingAPI.Apply(p).Bind(mat)
            n += 1
    st.GetRootLayer().Save()
    print(f"[restyle] {w}: {n} water meshes -> {'ice' if frozen else 'dark glossy water'}")
