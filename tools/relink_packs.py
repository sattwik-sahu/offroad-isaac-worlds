"""Re-point asset paths in built layers at assets/packs/ (one-off migration, safe to re-run).

    kpy tools/relink_packs.py <old Assets folder>   # e.g. /data/Assets, the folder that held Vegetation/, External_CC0/ ...

Every layer under assets/lib, assets/characters and worlds/ whose asset paths resolve into the old folder is
rewritten to a relative path into assets/packs/ (the layout of tools/paths.py).
"""
import glob
import os
import sys

from pxr import Sdf, UsdUtils

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from paths import PACKS, ROOT  # noqa: E402

OLD = os.path.normpath(os.path.abspath(sys.argv[1]))
MAP = {"wakawaka/south_african_slate_quarry_high": "megascans"}


def main():
    files = [f for pat in ("assets/lib/**/*.usd*", "assets/characters/**/*.usd*", "worlds/*/*.usd*")
             for f in glob.glob(os.path.join(ROOT, pat), recursive=True)]
    changed = 0
    for f in files:
        L = Sdf.Layer.FindOrOpen(f)
        if L is None:
            continue
        base = os.path.dirname(os.path.abspath(f))
        hit = [0]

        def fix(p):
            if not p or "://" in p:
                return p
            ab = os.path.normpath(os.path.join(base, p)) if not os.path.isabs(p) else p
            if not ab.startswith(OLD + "/"):
                return p
            rel = ab[len(OLD) + 1:]
            for a, b in MAP.items():
                if rel.startswith(a + "/"):
                    rel = b + rel[len(a):]
            hit[0] += 1
            return os.path.relpath(os.path.join(PACKS, rel), base)
        UsdUtils.ModifyAssetPaths(L, fix)
        if hit[0]:
            L.Save()
            changed += 1
            print(f"{os.path.relpath(f, ROOT)}: {hit[0]} paths")
    print(f"{changed} layers updated")


if __name__ == "__main__":
    main()
