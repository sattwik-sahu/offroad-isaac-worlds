"""Pack a built world into ONE self-contained .usdz: every layer, texture, MDL (and the textures an MDL loads itself)
the world needs, at their repo-relative paths, so relative references keep working inside the package; plus the world's nav/ folder
(occupancy map, heightmap, spawn/goal pairs), which spawn.launch.py reads straight from the package.

    source tools/usd_env.sh; kpy tools/package_world.py worlds/w2_woodland_dry      # -> worlds/w2_woodland_dry/w2_woodland_dry.usdz

Open it in Isaac Sim like any USD (File > Open, or open_stage("....usdz")). Only Kit's built-in MDLs (OmniPBR.mdl ...)
stay outside, and every Isaac Sim has those. The output is deterministic: files in sorted order, fixed timestamps, so
the same world (same config + seed) always packs to the same bytes.
"""
import os
import re
import struct
import sys
import zipfile

from pxr import Sdf, UsdUtils

ROOT = os.environ.get("OFFROAD_ROOT") or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MDL_TEX = re.compile(r'texture_2d\(\s*"([^"]+)"')


def missing_in_source(unresolved):
    """Relative unresolved paths are Kit's built-in MDLs (OmniPBR.mdl, gltf/pbr.mdl ...), found on Kit's MDL search
    path in every Isaac Sim. Absolute ones are files missing from a source pack itself: the world already renders
    without them, so warn and go on."""
    return sorted({u for u in unresolved if os.path.isabs(u.split("[", 1)[0])})


def mdl_deps(path, seen):
    """Textures an MDL file loads by itself (USD dependency analysis can't see these)."""
    if path in seen or not os.path.isfile(path):
        return
    seen.add(path)
    src = open(path, errors="ignore").read()
    d = os.path.dirname(path)
    for t in MDL_TEX.findall(src):
        if not t.startswith("/"):
            p = os.path.normpath(os.path.join(d, t))
            if os.path.isfile(p):
                seen.add(p)


def collect(root_layer):
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(root_layer)
    for m in missing_in_source(unresolved):
        print(f"[package] warning: missing in source, skipped: {os.path.relpath(m, ROOT)}")
    files = {l.realPath for l in layers}
    for a in assets:
        a = a.split("[", 1)[0]                       # inside another package: take the package itself
        files.add(a)
    mdls = set()
    for f in list(files):
        if f.endswith(".mdl"):
            mdl_deps(f, mdls)
    files |= mdls
    outside = [f for f in files if not os.path.abspath(f).startswith(ROOT + os.sep)]
    if outside:
        sys.exit(f"[package] files outside the repo, cannot be packed relatively: {outside[:5]}")
    return sorted(os.path.relpath(os.path.abspath(f), ROOT) for f in files)


def write_usdz(out, first, rels):
    """USDZ = uncompressed zip, first entry the root layer, every file's data 64-byte aligned."""
    tmp = out + ".part"
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_STORED, allowZip64=True) as z:
        for rel in [first] + [r for r in rels if r != first]:
            data = open(os.path.join(ROOT, rel), "rb").read()
            zi = zipfile.ZipInfo(rel, date_time=(1980, 1, 1, 0, 0, 0))
            zi.compress_type = zipfile.ZIP_STORED
            zi.external_attr = 0o644 << 16
            start = z.fp.tell() + 30 + len(rel.encode()) + 4
            pad = (-start) % 64
            zi.extra = struct.pack("<HH", 0x1986, pad) + b"\0" * pad
            z.writestr(zi, data)
    os.replace(tmp, out)


def verify(out):
    """Every dependency of the package must resolve inside it."""
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(out)
    leaks = [p for p in [l.realPath for l in layers] + list(assets) if not p.startswith(os.path.abspath(out))]
    if leaks:
        sys.exit(f"[package] not self-contained: {leaks[:5]}")
    if not Sdf.Layer.FindOrOpen(out).defaultPrim:
        sys.exit("[package] no default prim")


def main():
    wdir = os.path.abspath(sys.argv[1].rstrip("/"))
    name = os.path.basename(wdir)
    root = os.path.join(wdir, name + ".usda")
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(wdir, name + ".usdz")
    rels = collect(root)
    nav = os.path.join(wdir, "nav")                     # occupancy map, heightmap, spawn/goal pairs travel along
    rels += sorted(os.path.relpath(os.path.join(nav, f), ROOT) for f in os.listdir(nav) if os.path.isfile(os.path.join(nav, f)))
    write_usdz(out, os.path.relpath(root, ROOT), rels)
    verify(out)
    print(f"[package] {out}: {len(rels)} files, {os.path.getsize(out) / 1e6:.0f} MB, self-contained")


if __name__ == "__main__":
    main()
