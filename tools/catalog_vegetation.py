"""Catalog source vegetation/rock assets: units, bounds (from points), triangle cost
(unique vs. rendered incl. PointInstancer expansion), mesh/instancer counts, file size.

Run:  source tools/usd_env.sh; kpy tools/catalog_vegetation.py <root_dir> <out.json>
"""
import json
import os
import sys

import numpy as np
from pxr import Usd, UsdGeom


def mesh_tris(mesh):
    fvc = mesh.GetFaceVertexCountsAttr().Get()
    if fvc is None:
        return 0
    fvc = np.asarray(fvc)
    return int(np.maximum(fvc - 2, 0).sum())


def analyze(path):
    stage = Usd.Stage.Open(path, Usd.Stage.LoadAll)
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    up = UsdGeom.GetStageUpAxis(stage)
    xfc = UsdGeom.XformCache()
    pts_min = np.full(3, np.inf)
    pts_max = np.full(3, -np.inf)
    unique_tris = 0
    rendered_tris = 0
    n_mesh = 0
    n_pi = 0
    proto_paths = set()
    # pass 1: instancers -> prototype multiplicity
    multiplicity = {}
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if prim.IsA(UsdGeom.PointInstancer):
            n_pi += 1
            pi = UsdGeom.PointInstancer(prim)
            idx = pi.GetProtoIndicesAttr().Get() or []
            protos = pi.GetPrototypesRel().GetTargets()
            counts = np.bincount(np.asarray(idx, dtype=int), minlength=len(protos)) if len(idx) else np.zeros(len(protos))
            for p, c in zip(protos, counts):
                multiplicity[str(p)] = multiplicity.get(str(p), 0) + int(c)
                proto_paths.add(str(p))
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        img = UsdGeom.Imageable(prim)
        if img.ComputePurpose() not in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render):
            continue
        n_mesh += 1
        m = UsdGeom.Mesh(prim)
        t = mesh_tris(m)
        unique_tris += t
        ppath = str(prim.GetPath())
        mult = 1
        in_proto = False
        for pp, c in multiplicity.items():
            if ppath == pp or ppath.startswith(pp + "/"):
                mult = c
                in_proto = True
                break
        rendered_tris += t * mult
        if in_proto:
            continue  # bounds of prototypes not meaningful in-place
        pts = m.GetPointsAttr().Get()
        if pts is None or len(pts) == 0:
            continue
        P = np.asarray(pts, dtype=np.float64)
        M = np.asarray(xfc.GetLocalToWorldTransform(prim), dtype=np.float64)
        Pw = P @ M[:3, :3] + M[3, :3]
        pts_min = np.minimum(pts_min, Pw.min(0))
        pts_max = np.maximum(pts_max, Pw.max(0))
    # bbox of whole stage including instancers (may be empty for some assets)
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    dp = stage.GetDefaultPrim() or stage.GetPseudoRoot()
    rng = bc.ComputeWorldBound(dp).ComputeAlignedRange()
    full = None if rng.IsEmpty() else [list(rng.GetMin()), list(rng.GetMax())]
    s = mpu
    return {
        "path": path,
        "file_mb": round(os.path.getsize(path) / 1e6, 2),
        "mpu": mpu,
        "up": up,
        "default_prim": str(dp.GetPath()),
        "meshes": n_mesh,
        "point_instancers": n_pi,
        "unique_tris": unique_tris,
        "rendered_tris": rendered_tris,
        "mesh_bounds_m": None if not np.isfinite(pts_min).all() else [list(pts_min * s), list(pts_max * s)],
        "bbox_m": None if full is None else [[v * s for v in full[0]], [v * s for v in full[1]]],
    }


def main():
    root, out = sys.argv[1], sys.argv[2]
    res = []
    for d, _, files in os.walk(root):
        if "/." in d or "materials" in d or "SubUSDs" in d:
            continue
        for f in sorted(files):
            if f.endswith((".usd", ".usda", ".usdc")) and not f.startswith("."):
                p = os.path.join(d, f)
                try:
                    r = analyze(p)
                except Exception as e:  # noqa
                    r = {"path": p, "error": str(e)}
                res.append(r)
                b = r.get("mesh_bounds_m") or r.get("bbox_m")
                size = "" if not b else "x".join(f"{b[1][i]-b[0][i]:.2f}" for i in range(3))
                print(f"{os.path.relpath(p, root):55s} tris={r.get('unique_tris',0):>8} rend={r.get('rendered_tris',0):>9} PI={r.get('point_instancers',0):>3} size={size}", flush=True)
    json.dump(res, open(out, "w"), indent=1)


if __name__ == "__main__":
    main()
