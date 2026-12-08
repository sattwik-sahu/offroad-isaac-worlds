"""Stage 2: author one metre-scale "interface" wrapper per prototype in assets/lib/<group>/<name>.usda

  /Asset                (Xform, kind=component, defaultPrim; customData offroad:* metadata)
    /Asset/Visual       (instanceable=true, references source; cm sources get xformOp:scale:unitsResolve=0.01)
    /Asset/Collision    (purpose=guide -> never rendered / never seen by RTX sensors)
        Trunk  Capsule           (tree)          CollisionAPI
        Hull   Mesh convexHull   (rock/log/shrub_solid/debris)  CollisionAPI + MeshCollisionAPI
        Core   Mesh convexHull   (shrub_woody: octagonal prism around the stems, ~40 % of the canopy radius)
        Decomp Mesh convexDecomposition (concave rocks, roots)
Ground-cover / soft-shrub prototypes get no Collision prim.

Run:  source tools/usd_env.sh; kpy tools/build_asset_lib.py
"""
import json
import os
import re
import sys

import numpy as np
from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt, PhysxSchema
from scipy.spatial import ConvexHull

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from asset_registry import REGISTRY  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
from paths import VEGETATION as VEG_ROOT  # noqa: E402
NORM = json.load(open(f"{ROOT}/assets/catalog/normalized.json"))
TRUNK_RE = re.compile(r"bark|trunk|_base|stem|stalk", re.I)
RNG = np.random.default_rng(0)


def collect_points(stage, mpu, trunk_only=False):
    """World-space (metres) points of render meshes; skips PointInstancer prototypes."""
    xfc = UsdGeom.XformCache()
    pts, trunk = [], []
    it = iter(Usd.PrimRange(stage.GetPseudoRoot()))
    for prim in it:
        if prim.IsA(UsdGeom.PointInstancer):
            it.PruneChildren()
            continue
        if not prim.IsA(UsdGeom.Mesh):
            continue
        if UsdGeom.Imageable(prim).ComputePurpose() not in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render):
            continue
        P = UsdGeom.Mesh(prim).GetPointsAttr().Get()
        if P is None or len(P) == 0:
            continue
        P = np.asarray(P, float)
        M = np.asarray(xfc.GetLocalToWorldTransform(prim), float)
        Pw = (P @ M[:3, :3] + M[3, :3]) * mpu
        pts.append(Pw)
        mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        label = prim.GetName() + " " + (mat.GetPrim().GetName() if mat else "")
        if TRUNK_RE.search(label):
            trunk.append(Pw)
    allp = np.concatenate(pts) if pts else np.zeros((0, 3))
    tr = np.concatenate(trunk) if trunk else None
    return allp, tr


def full_bounds(stage, mpu):
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    r = bc.ComputeWorldBound(stage.GetPseudoRoot()).ComputeAlignedRange()
    if r.IsEmpty():
        return None
    return np.array(r.GetMin()) * mpu, np.array(r.GetMax()) * mpu


def hull_mesh(points, shrink=1.0, zclip=None, max_pts=4000):
    P = points
    if zclip is not None:
        P = P[P[:, 2] <= zclip]
    if len(P) > max_pts:
        P = P[RNG.choice(len(P), max_pts, replace=False)]
    c = P.mean(0)
    c[2] = P[:, 2].min()
    P = c + (P - c) * shrink
    h = ConvexHull(P)
    used = np.unique(h.simplices)
    remap = -np.ones(len(P), int)
    remap[used] = np.arange(len(used))
    V = P[used]
    F = remap[h.simplices]
    # orient outward
    ctr = V.mean(0)
    for k, f in enumerate(F):
        n = np.cross(V[f[1]] - V[f[0]], V[f[2]] - V[f[0]])
        if np.dot(n, V[f[0]] - ctr) < 0:
            F[k] = f[[0, 2, 1]]
    return V, F


def add_collider(prim, approx=None):
    UsdPhysics.CollisionAPI.Apply(prim)
    if approx:
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(approx)
    pc = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    pc.CreateContactOffsetAttr(0.02)
    pc.CreateRestOffsetAttr(0.0)
    if approx == "convexDecomposition":
        d = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(prim)
        d.CreateMaxConvexHullsAttr(12)
        d.CreateHullVertexLimitAttr(32)
        d.CreateVoxelResolutionAttr(200000)
        d.CreateShrinkWrapAttr(True)
    elif approx == "convexHull":
        PhysxSchema.PhysxConvexHullCollisionAPI.Apply(prim).CreateHullVertexLimitAttr(48)


def write_mesh(stage, path, V, F):
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(V, np.float32)))
    m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(F), 3, np.int32)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.asarray(F, np.int32).ravel()))
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateExtentAttr([Gf.Vec3f(*np.min(V, 0).tolist()), Gf.Vec3f(*np.max(V, 0).tolist())])
    return m


def geo_triangles(geo_stage):
    Vs, Fs, off = [], [], 0
    for p in geo_stage.Traverse():
        if not p.IsA(UsdGeom.Mesh):
            continue
        m = UsdGeom.Mesh(p)
        P = np.asarray(m.GetPointsAttr().Get(), float)
        c = np.asarray(m.GetFaceVertexCountsAttr().Get(), int)
        idx = np.asarray(m.GetFaceVertexIndicesAttr().Get(), int)
        st = np.concatenate([[0], np.cumsum(c)[:-1]])
        tris = []
        for k in range(1, c.max() - 1):
            sel = c > k + 1
            tris.append(np.stack([idx[st[sel]], idx[st[sel] + k], idx[st[sel] + k + 1]], 1))
        Vs.append(P)
        Fs.append(np.concatenate(tris) + off)
        off += len(P)
    return np.concatenate(Vs), np.concatenate(Fs)


def _ci_find(path):
    """Case-insensitive / alternate-extension lookup for a missing texture file."""
    d, b = os.path.split(path)
    if not os.path.isdir(d):
        return None
    stem = os.path.splitext(b)[0].lower()
    for f in os.listdir(d):
        if f.lower() == b.lower() or os.path.splitext(f)[0].lower() == stem:
            return os.path.join(d, f)
    return None


def texture_fix_layer(src_file, name):
    """Small repairs to Vegetation pack assets, authored as a layer that sublayers the original:
    * materials that reference textures with the wrong case (authored on Windows): fix the asset paths;
    * empty meshes (no points; e.g. Red_Cedar): deactivate them. PhysX ignores them, Newton's USD importer fails on them.
    Returns (file to reference, number of fixes): the fix layer, or the original if nothing needed fixing."""
    st = Usd.Stage.Open(src_file, Usd.Stage.LoadAll)
    fixes = []
    empty = [p.GetPath() for p in st.Traverse()
             if p.IsA(UsdGeom.Mesh) and len(UsdGeom.Mesh(p).GetPointsAttr().Get() or []) == 0]
    for prim in st.Traverse():
        if not prim.IsA(UsdShade.Shader):
            continue
        for inp in UsdShade.Shader(prim).GetInputs():
            v = inp.Get()
            if not isinstance(v, Sdf.AssetPath) or not v.path or v.resolvedPath:
                continue
            layer_dir = os.path.dirname(src_file)
            for spec in inp.GetAttr().GetPropertyStack():
                layer_dir = os.path.dirname(spec.layer.realPath)
                break
            cand = _ci_find(os.path.normpath(os.path.join(layer_dir, v.path)))
            if cand:
                fixes.append((prim.GetPath(), inp.GetFullName(), cand))
    if not fixes and not empty:
        return src_file, 0
    out = f"{ROOT}/assets/lib/vegetation/_fix/{name}.usda"
    os.makedirs(os.path.dirname(out), exist_ok=True)
    lay = Sdf.Layer.CreateNew(out)
    lay.subLayerPaths.append(os.path.relpath(src_file, os.path.dirname(out)))
    src_layer = Sdf.Layer.FindOrOpen(src_file)
    lay.defaultPrim = src_layer.defaultPrim
    lay.SetMetersPerUnit = None
    fst = Usd.Stage.Open(lay)
    for pp, attr, cand in fixes:
        a = fst.OverridePrim(pp).CreateAttribute(attr, Sdf.ValueTypeNames.Asset)
        a.Set(Sdf.AssetPath(os.path.relpath(cand, os.path.dirname(out))))
    for pp in empty:
        fst.OverridePrim(pp).SetActive(False)
    UsdGeom.SetStageMetersPerUnit(fst, UsdGeom.GetStageMetersPerUnit(st))
    UsdGeom.SetStageUpAxis(fst, UsdGeom.GetStageUpAxis(st))
    lay.Save()
    return out, len(fixes) + len(empty)


def build(name, spec):
    src = spec["src"]
    cls = spec["cls"]
    if src.startswith("veg:"):
        src_file = os.path.join(VEG_ROOT, src[4:])
        group = "vegetation"
    else:
        info = NORM[src[4:]]
        src_file = os.path.join(ROOT, info["file"])
        group = info["cat"]
    out = f"{ROOT}/assets/lib/{group}/{name}.usda"
    os.makedirs(os.path.dirname(out), exist_ok=True)
    s_src = Usd.Stage.Open(src_file, Usd.Stage.LoadAll)
    mpu = UsdGeom.GetStageMetersPerUnit(s_src)
    pts, trunk = collect_points(s_src, mpu)
    fb = full_bounds(s_src, mpu)
    if len(pts) == 0 and fb is not None:
        pts = np.array([fb[0], fb[1]])
    lo, hi = (pts.min(0), pts.max(0)) if fb is None else (np.minimum(fb[0], pts.min(0)), np.maximum(fb[1], pts.max(0)))
    # base pivot offset (vegetation pack pivots are already at base; normalized libs too)
    height = float(hi[2] - max(lo[2], 0.0))
    radius = float(max(abs(lo[0]), abs(hi[0]), abs(lo[1]), abs(hi[1])))

    stage = Usd.Stage.CreateNew(out)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    asset = UsdGeom.Xform.Define(stage, "/Asset")
    stage.SetDefaultPrim(asset.GetPrim())
    Usd.ModelAPI(asset.GetPrim()).SetKind(Kind.Tokens.component)
    vis = UsdGeom.Xform.Define(stage, "/Asset/Visual")
    ref_file, nfix = texture_fix_layer(src_file, name) if src.startswith("veg:") else (src_file, 0)
    vis.GetPrim().GetReferences().AddReference(os.path.relpath(ref_file, os.path.dirname(out)))
    if abs(mpu - 1.0) > 1e-9:
        vis.AddScaleOp(UsdGeom.XformOp.PrecisionFloat, "unitsResolve").Set(Gf.Vec3f(mpu, mpu, mpu))
    vis.GetPrim().SetInstanceable(True)

    meta = {"cls": cls, "phys": spec["phys"], "height": round(height, 3), "radius": round(radius, 3),
            "size": [round(float(v), 3) for v in (hi - lo)], "source": os.path.relpath(src_file, ROOT), "texture_fixes": nfix}
    coll_root = None
    if cls in ("tree", "shrub_solid", "shrub_woody", "rock", "log", "debris"):
        coll_root = UsdGeom.Xform.Define(stage, "/Asset/Collision")
        coll_root.CreatePurposeAttr(UsdGeom.Tokens.guide)
    if cls == "tree":
        T = trunk if trunk is not None and len(trunk) > 50 else pts
        zmin = T[:, 2].min()
        base = T[T[:, 2] < zmin + 0.35]
        if len(base) < 10:
            base = T[T[:, 2] < zmin + 0.1 * height]
        c = np.median(base[:, :2], 0)
        r = float(np.clip(np.percentile(np.linalg.norm(base[:, :2] - c, axis=1), 85), 0.04, 0.6))
        # grow the trunk upward until the cross-section radius jumps (first fork), max 3.5 m
        hb = 0.6
        for z0 in np.arange(zmin + 0.3, zmin + 3.5, 0.15):
            b = T[(T[:, 2] >= z0) & (T[:, 2] < z0 + 0.15)]
            if len(b) < 5:
                continue
            if np.percentile(np.linalg.norm(b[:, :2] - c, axis=1), 50) > max(2.2 * r, r + 0.12):
                break
            hb = z0 + 0.15 - zmin
        h = float(np.clip(hb, 0.8, 3.5))
        r = float(min(r, 0.05 + 0.04 * height))  # conifer trunk meshes include branch stubs
        cap = UsdGeom.Capsule.Define(stage, "/Asset/Collision/Trunk")
        cap.CreateAxisAttr("Z")
        cap.CreateRadiusAttr(r)
        cap.CreateHeightAttr(max(h - 2 * r, 0.01))
        cap.AddTranslateOp().Set(Gf.Vec3d(float(c[0]), float(c[1]), h / 2 - 0.2))
        add_collider(cap.GetPrim())
        meta["trunk_r"] = round(r, 3)
        meta["trunk_xy"] = [round(float(c[0]), 3), round(float(c[1]), 3)]
    elif cls == "shrub_solid":
        if len(pts) < 50:  # geometry lives in PointInstancers: use an octagonal prism from full bounds
            a = np.linspace(0, 2 * np.pi, 8, endpoint=False)
            ring = np.stack([0.7 * radius * np.cos(a), 0.7 * radius * np.sin(a)], 1)
            pts = np.concatenate([np.c_[ring, np.zeros(8)], np.c_[ring, np.full(8, 0.7 * height)]])
        V, F = hull_mesh(pts, shrink=0.8, zclip=lo[2] + 0.75 * height)
        add_collider(write_mesh(stage, "/Asset/Collision/Hull", V, F).GetPrim(), "convexHull")
    elif cls == "shrub_woody":
        # stems / rigid leaves: the core of the plant where the stems meet the ground. Centre = median of the
        # lowest points (the stem base), radius ~40 % of the canopy radius, up to 70 % of the height (max 1.5 m)
        low = pts[pts[:, 2] < lo[2] + 0.25 * height] if len(pts) > 50 else pts
        c = np.median(low[:, :2], 0) if len(low) else np.zeros(2)
        rc = float(np.clip(0.4 * radius, 0.12, 0.9))
        hc = float(np.clip(0.7 * height, 0.35, 1.5))
        a = np.linspace(0, 2 * np.pi, 8, endpoint=False)
        ring = np.stack([c[0] + rc * np.cos(a), c[1] + rc * np.sin(a)], 1)
        V = np.concatenate([np.c_[ring, np.full(8, max(lo[2], 0.0) - 0.05)], np.c_[ring, np.full(8, max(lo[2], 0.0) + hc)]])
        V, F = hull_mesh(V)
        add_collider(write_mesh(stage, "/Asset/Collision/Core", V, F).GetPrim(), "convexHull")
        meta["core_r"] = round(rc, 3)
        meta["core_h"] = round(hc, 3)
    elif cls in ("rock", "log", "debris"):
        if spec.get("concave"):
            V, F = geo_triangles(s_src)
            add_collider(write_mesh(stage, "/Asset/Collision/Decomp", V * mpu, F).GetPrim(), "convexDecomposition")
        else:
            V, F = hull_mesh(pts)
            add_collider(write_mesh(stage, "/Asset/Collision/Hull", V, F).GetPrim(), "convexHull")
            if cls == "debris":
                hull = ConvexHull(V)
                meta["volume"] = round(float(hull.volume), 6)
    for k, v in meta.items():
        if isinstance(v, list):
            v = Vt.DoubleArray([float(x) for x in v])
        asset.GetPrim().SetCustomDataByKey(f"offroad:{k}", v)
    stage.GetRootLayer().Save()
    return dict(name=name, file=os.path.relpath(out, ROOT), **meta)


def main():
    only = set(sys.argv[1:])      # optional: rebuild just these prototypes (or classes), keep the rest
    lib_path = f"{ROOT}/assets/catalog/library.json"
    lib = json.load(open(lib_path)) if only and os.path.exists(lib_path) else {}
    for name, spec in REGISTRY.items():
        if only and name not in only and spec["cls"] not in only:
            continue
        try:
            lib[name] = build(name, spec)
        except Exception as e:  # noqa
            print("FAIL", name, repr(e))
            continue
        m = lib[name]
        print(f"{m['cls']:12s} {name:28s} h={m['height']:6.2f} r={m['radius']:5.2f} trunk_r={m.get('trunk_r', '-')}",
              flush=True)
    json.dump(lib, open(f"{ROOT}/assets/catalog/library.json", "w"), indent=1)
    print(len(lib), "wrappers")


if __name__ == "__main__":
    main()
