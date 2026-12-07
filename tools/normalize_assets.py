"""Stage 1b: normalize converted / downloaded assets into clean, metre-scale, Z-up geometry layers.

For every source asset this writes  assets/lib/<category>/geo/<name>.usdc  containing
  /Asset (Xform, kind=component, defaultPrim)
    /Asset/Geom/<mesh>        merged per-material mesh, base-centred pivot (x,y centred, z_min = 0)
    /Asset/Looks/<mat>        OmniPBR (MDL) + UsdPreviewSurface fallback (dual shader)
Textures: Megascans 4K maps are downscaled to <= 2K (1K for small rocks) into assets/textures/<id>/;
Poly Haven 2K textures are referenced in place (relative paths).

Run:  source tools/usd_env.sh; kpy tools/normalize_assets.py [--only name1,name2]
"""
import glob
import json
import os
import sys

import numpy as np
from PIL import Image
from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdShade, Vt

Image.MAX_IMAGE_PIXELS = None
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
ASSETS = os.environ.get("OFFROAD_ASSET_ROOT", os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "Assets")))
MS_SRC = f"{ASSETS}/wakawaka/south_african_slate_quarry_high"
MS_RAW = os.environ.get("MS_RAW", "/tmp/claude-1000/s/876381342580/scratchpad/raw_ms")
PH = f"{ASSETS}/External_CC0/models"
LIB = f"{ROOT}/assets/lib"
TEX = f"{ROOT}/assets/textures"

# ----------------------------------------------------------------------------------------------
# Source list.  category -> used by build_asset_lib for collision class.
# ----------------------------------------------------------------------------------------------
MS_SCANS = sorted(d for d in os.listdir(MS_SRC) if glob.glob(f"{MS_SRC}/{d}/{d}.fbx"))
PH_ROCKS = ["boulder_01", "namaqualand_boulder_02", "namaqualand_boulder_03", "namaqualand_boulder_04",
            "namaqualand_boulder_05", "namaqualand_boulder_06", "namaqualand_boulders_01", "namaqualand_rocks_01",
            "namaqualand_stones_01", "namaqualand_cliff_01", "rock_07", "rock_09", "stone_01",
            "rock_moss_set_01", "rock_moss_set_02", "rock_face_01", "rock_face_02"]
PH_WOOD = ["dead_tree_trunk", "dead_tree_trunk_02", "dead_quiver_trunk", "tree_stump_01", "tree_stump_02"]
PH_BRANCH = ["dry_branches_medium_01", "dead_quiver_branch_01", "dead_quiver_branch_02"]
PH_ROOTS = ["root_cluster_01", "root_cluster_02", "single_root", "pine_roots"]
PH_PLANTS = ["fern_02", "wild_rooibos_bush", "shrub_02", "shrub_03", "shrub_04"]
MS_PLANTS = {  # Megascans atlas plants, use mid LODs (LOD0 is up to 1.7M verts)
    "wk1ncbxja": ["VarA_LOD2", "VarC_LOD2", "VarE_LOD2", "VarG_LOD2"],
    "uddmcgbia": ["VarA_LOD1", "VarD_LOD1", "VarF_LOD1"],
}


def sources():
    out = []
    for s in MS_SCANS:
        out.append(dict(name=f"ms_{s}", cat="rocks_ms", kind="ms_scan", id=s,
                        raw=f"{MS_RAW}/{s}/{s}.usd"))
    for cat, ids in (("rocks_ph", PH_ROCKS), ("wood", PH_WOOD), ("branches", PH_BRANCH),
                     ("roots", PH_ROOTS), ("plants_ph", PH_PLANTS)):
        for i in ids:
            f = glob.glob(f"{PH}/{i}/*.usdc")
            if not f:
                continue
            # Poly Haven files are often variant sets laid out side by side -> one asset per child
            st = Usd.Stage.Open(f[0])
            kids = [c for c in st.GetDefaultPrim().GetChildren()
                    if any(p.IsA(UsdGeom.Mesh) for p in Usd.PrimRange(c))]
            if len(kids) <= 1:
                out.append(dict(name=i, cat=cat, kind="polyhaven", id=i, raw=f[0], sub=None))
            else:
                for c in kids:
                    suf = c.GetName().replace(i, "").replace("_LOD0", "").strip("_") or c.GetName()
                    out.append(dict(name=f"{i}_{suf}", cat=cat, kind="polyhaven", id=i, raw=f[0],
                                    sub=str(c.GetPath())))
    for pid, vars_ in MS_PLANTS.items():
        for v in vars_:
            out.append(dict(name=f"ms_{pid}_{v}", cat="plants_ms", kind="ms_plant", id=pid,
                            raw=f"{MS_RAW}/{pid}/{pid}_{v}.usd"))
    return out


# ----------------------------------------------------------------------------------------------
def read_primvar(prim, name):
    pv = UsdGeom.PrimvarsAPI(prim).GetPrimvar(name)
    if not pv or not pv.HasValue():
        return None, None
    return pv.ComputeFlattened(), pv.GetInterpolation()


def to_facevarying(values, interp, indices, counts):
    """Return faceVarying array for a primvar given its interpolation."""
    v = np.asarray(values)
    if interp == UsdGeom.Tokens.faceVarying:
        return v
    if interp in (UsdGeom.Tokens.vertex, UsdGeom.Tokens.varying):
        return v[indices]
    if interp == UsdGeom.Tokens.uniform:
        return np.repeat(v, counts, axis=0)
    if interp == UsdGeom.Tokens.constant:
        return np.repeat(v[:1], len(indices), axis=0)
    return None


def compute_fv_normals(P, counts, indices):
    """Smooth vertex normals (area weighted) expanded to faceVarying."""
    N = np.zeros_like(P)
    start = 0
    # fan triangulation for normal computation
    starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
    for k in range(1, counts.max() - 1):
        sel = counts > k + 1
        i0 = indices[starts[sel]]
        i1 = indices[starts[sel] + k]
        i2 = indices[starts[sel] + k + 1]
        fn = np.cross(P[i1] - P[i0], P[i2] - P[i0])
        for ii in (i0, i1, i2):
            np.add.at(N, ii, fn)
    N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)
    return N[indices]


def find_material_textures(stage, mesh_prim):
    mat, _ = UsdShade.MaterialBindingAPI(mesh_prim).ComputeBoundMaterial()
    tex = {}
    if not mat:
        return tex
    for p in Usd.PrimRange(mat.GetPrim()):
        sh = UsdShade.Shader(p)
        if not sh:
            continue
        for inp in sh.GetInputs():
            v = inp.Get()
            if isinstance(v, Sdf.AssetPath) and v.path:
                path = v.resolvedPath or os.path.join(os.path.dirname(stage.GetRootLayer().realPath), v.path)
                if not os.path.exists(path):  # Poly Haven API may deliver .jpg where the usdc says .exr
                    alt = glob.glob(os.path.splitext(path)[0] + ".*")
                    path = alt[0] if alt else path
                b = os.path.basename(path).lower()
                if "_diff_" in b or "_col" in b or "albedo" in b or "basecolor" in b:
                    tex["diffuse"] = path
                elif "nor_gl" in b or "normal" in b:
                    tex["normal"] = path
                elif "rough" in b:
                    tex["rough"] = path
                elif "_arm_" in b:
                    tex["arm"] = path
                elif "alpha" in b or "opacity" in b:
                    tex["opacity"] = path
                elif "_ao_" in b:
                    tex["ao"] = path
    return tex


def extract(src):
    """Return list of (P, counts, indices, N_fv, UV_fv, texdict) in metres, Z-up."""
    stage = Usd.Stage.Open(src["raw"], Usd.Stage.LoadAll)
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    yup = UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.y
    R = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float) if yup else np.eye(3)  # row-vector: (x,y,z)->(x,-z,y)
    xfc = UsdGeom.XformCache()
    groups = {}
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        if src.get("sub") and not str(prim.GetPath()).startswith(src["sub"] + "/"):
            continue
        if UsdGeom.Imageable(prim).ComputePurpose() not in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render):
            continue
        if UsdGeom.Imageable(prim).ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        m = UsdGeom.Mesh(prim)
        P = np.asarray(m.GetPointsAttr().Get(), float)
        counts = np.asarray(m.GetFaceVertexCountsAttr().Get(), int)
        idx = np.asarray(m.GetFaceVertexIndicesAttr().Get(), int)
        if len(P) == 0 or len(counts) == 0:
            continue
        M = np.asarray(xfc.GetLocalToWorldTransform(prim), float)
        Pw = (P @ M[:3, :3] + M[3, :3]) * mpu
        Pw = Pw @ R
        # normals
        N = None
        nvals, ninterp = read_primvar(prim, "normals")
        if nvals is None and m.GetNormalsAttr().HasValue():
            nvals, ninterp = m.GetNormalsAttr().Get(), m.GetNormalsInterpolation()
        if nvals is not None:
            N = to_facevarying(nvals, ninterp, idx, counts)
            if N is not None:
                Nm = np.linalg.inv(M[:3, :3]).T  # normal matrix (row-vector convention)
                N = (np.asarray(N, float) @ Nm) @ R
                N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)
        if N is None or len(N) != len(idx):
            N = compute_fv_normals(Pw, counts, idx)
        uv = None
        for nm in ("st", "st0", "UVMap", "map1", "uv"):
            uvals, uinterp = read_primvar(prim, nm)
            if uvals is not None:
                uv = to_facevarying(uvals, uinterp, idx, counts)
                break
        if uv is None:
            uv = np.zeros((len(idx), 2))
        tex = find_material_textures(stage, prim) if src["kind"] == "polyhaven" else {}
        key = json.dumps(tex, sort_keys=True)
        groups.setdefault(key, []).append((Pw, counts, idx, np.asarray(N, float), np.asarray(uv, float), tex))
    out = []
    for key, parts in groups.items():
        Ps, Cs, Is, Ns, Us = [], [], [], [], []
        off = 0
        for Pw, c, i, n, u, _ in parts:
            Ps.append(Pw); Cs.append(c); Is.append(i + off); Ns.append(n); Us.append(u)
            off += len(Pw)
        out.append((np.concatenate(Ps), np.concatenate(Cs), np.concatenate(Is), np.concatenate(Ns),
                    np.concatenate(Us), parts[0][5]))
    return out


def downscale(src_path, dst_path, max_res):
    if os.path.exists(dst_path):
        return dst_path
    os.makedirs(os.path.dirname(dst_path), exist_ok=True)
    im = Image.open(src_path)
    im.draft(im.mode, (max_res, max_res))
    if any(k in os.path.basename(dst_path) for k in ("_ao_", "_rough_", "_opacity_", "_translucency_")):
        # Megascans plant masks are packed in the red channel only -> make them true greyscale
        im = im.convert("RGB").getchannel("R") if im.mode in ("RGB", "RGBA") else im.convert("L")
    if max(im.size) > max_res:
        im = im.resize((max_res, max_res), Image.LANCZOS)
    if im.mode not in ("RGB", "L"):
        im = im.convert("RGB")
    im.save(dst_path, quality=92)
    return dst_path


def ms_textures(asset_id, max_res, plant=False):
    d = f"{MS_SRC}/{asset_id}"
    # exclude billboard (impostor) atlases: "*_Billboard_Opacity.jpg" also matches "*_Opacity.jpg"
    pick = lambda pat: (sorted(x for x in glob.glob(f"{d}/*_{pat}.jpg") if "Billboard" not in x) or [None])[0]  # noqa: E731
    m = {"diffuse": pick("BaseColor") or pick("Basecolor") or pick("Albedo"), "normal": pick("Normal"),
         "rough": pick("Roughness"), "ao": pick("AO")}
    if plant:
        m["opacity"] = pick("Opacity")
        m["translucency"] = pick("Translucency")
    out = {}
    for k, p in m.items():
        if p:
            res = max_res if k in ("diffuse", "normal") else max_res // 2
            out[k] = downscale(p, f"{TEX}/{asset_id}/{asset_id}_{k}_{res}.jpg", res)
    return out


def rel(path, from_file):
    return os.path.relpath(path, os.path.dirname(from_file))


def make_material(stage, mat_path, tex, out_file, plant=False):
    mat = UsdShade.Material.Define(stage, mat_path)
    # --- OmniPBR (RTX) -------------------------------------------------------------------------
    sh = UsdShade.Shader.Define(stage, f"{mat_path}/OmniPBR")
    sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    sh.SetSourceAsset("OmniPBR.mdl", "mdl")
    sh.SetSourceAssetSubIdentifier("OmniPBR", "mdl")

    def tin(name, key, cs):
        if key in tex:
            a = sh.CreateInput(name, Sdf.ValueTypeNames.Asset)
            a.Set(Sdf.AssetPath(rel(tex[key], out_file)))
            a.GetAttr().SetColorSpace(cs)

    tin("diffuse_texture", "diffuse", "sRGB")
    tin("normalmap_texture", "normal", "raw")
    tin("reflectionroughness_texture", "rough", "raw")
    tin("ao_texture", "ao", "raw")
    if "rough" in tex:
        sh.CreateInput("reflection_roughness_texture_influence", Sdf.ValueTypeNames.Float).Set(1.0)
    else:
        sh.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(0.8)
    if "ao" in tex:
        sh.CreateInput("ao_to_diffuse", Sdf.ValueTypeNames.Float).Set(1.0)
    sh.CreateInput("specular_level", Sdf.ValueTypeNames.Float).Set(0.3)
    if plant and "opacity" in tex:
        sh.CreateInput("enable_opacity", Sdf.ValueTypeNames.Bool).Set(True)
        sh.CreateInput("enable_opacity_texture", Sdf.ValueTypeNames.Bool).Set(True)
        tin("opacity_texture", "opacity", "raw")
        sh.CreateInput("opacity_mode", Sdf.ValueTypeNames.Int).Set(3)  # mono_maximum: works for grey or red-channel masks (jpg has no alpha)
        sh.CreateInput("opacity_threshold", Sdf.ValueTypeNames.Float).Set(0.5)
    mdl_out = sh.CreateOutput("out", Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput("mdl").ConnectToSource(mdl_out)
    mat.CreateDisplacementOutput("mdl").ConnectToSource(mdl_out)
    mat.CreateVolumeOutput("mdl").ConnectToSource(mdl_out)
    # --- UsdPreviewSurface fallback ---------------------------------------------------------------
    ps = UsdShade.Shader.Define(stage, f"{mat_path}/PreviewSurface")
    ps.CreateIdAttr("UsdPreviewSurface")
    rd = UsdShade.Shader.Define(stage, f"{mat_path}/stReader")
    rd.CreateIdAttr("UsdPrimvarReader_float2")
    rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    st_out = rd.CreateOutput("result", Sdf.ValueTypeNames.Float2)

    def uvtex(nm, key, cs):
        t = UsdShade.Shader.Define(stage, f"{mat_path}/{nm}")
        t.CreateIdAttr("UsdUVTexture")
        t.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(rel(tex[key], out_file)))
        t.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(cs)
        t.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st_out)
        t.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        t.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
        return t

    if "diffuse" in tex:
        t = uvtex("diffuseTex", "diffuse", "sRGB")
        ps.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
            t.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
    if "normal" in tex:
        t = uvtex("normalTex", "normal", "raw")
        t.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2, 2, 2, 1))
        t.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1, -1, -1, 0))
        ps.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(
            t.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
    if "rough" in tex:
        t = uvtex("roughTex", "rough", "raw")
        ps.CreateInput("roughness", Sdf.ValueTypeNames.Float).ConnectToSource(
            t.CreateOutput("r", Sdf.ValueTypeNames.Float))
    else:
        ps.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.8)
    if plant and "opacity" in tex:
        t = uvtex("opacityTex", "opacity", "raw")
        ps.CreateInput("opacity", Sdf.ValueTypeNames.Float).ConnectToSource(
            t.CreateOutput("r", Sdf.ValueTypeNames.Float))
        ps.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float).Set(0.5)
    mat.CreateSurfaceOutput().ConnectToSource(ps.CreateOutput("surface", Sdf.ValueTypeNames.Token))
    return mat


def write_asset(src, parts):
    out_file = f"{LIB}/{src['cat']}/geo/{src['name']}.usdc"
    os.makedirs(os.path.dirname(out_file), exist_ok=True)
    allP = np.concatenate([p[0] for p in parts])
    lo, hi = allP.min(0), allP.max(0)
    pivot = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])
    size = hi - lo
    stage = Usd.Stage.CreateNew(out_file)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, "/Asset")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind(Kind.Tokens.component)
    UsdGeom.Scope.Define(stage, "/Asset/Geom")
    UsdGeom.Scope.Define(stage, "/Asset/Looks")
    small = size.max() < 0.5
    tris = 0
    for k, (P, counts, idx, N, UV, tex) in enumerate(parts):
        if src["kind"] == "ms_scan":
            tex = ms_textures(src["id"], 1024 if small else 2048)
        elif src["kind"] == "ms_plant":
            tex = ms_textures(src["id"], 2048, plant=True)
        mesh = UsdGeom.Mesh.Define(stage, f"/Asset/Geom/mesh_{k}")
        Pc = (P - pivot).astype(np.float32)
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(Pc))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(counts.astype(np.int32)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(idx.astype(np.int32)))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateDoubleSidedAttr(src["kind"] in ("ms_plant",) or src["cat"] == "plants_ph")
        nv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("normals", Sdf.ValueTypeNames.Normal3fArray,
                                                     UsdGeom.Tokens.faceVarying)
        nv.Set(Vt.Vec3fArray.FromNumpy(N.astype(np.float32)))
        st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                     UsdGeom.Tokens.faceVarying)
        st.Set(Vt.Vec2fArray.FromNumpy(UV.astype(np.float32)))
        mesh.CreateExtentAttr([Gf.Vec3f(*Pc.min(0).tolist()), Gf.Vec3f(*Pc.max(0).tolist())])
        mat = make_material(stage, f"/Asset/Looks/M_{k}", tex, out_file,
                            plant=src["kind"] == "ms_plant" or src["cat"] == "plants_ph")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
        tris += int(np.maximum(counts - 2, 0).sum())
    root.GetPrim().SetCustomDataByKey("offroad:size_m", Gf.Vec3d(*size.tolist()))
    root.GetPrim().SetCustomDataByKey("offroad:source", src["raw"])
    stage.GetRootLayer().Save()
    return dict(name=src["name"], cat=src["cat"], file=os.path.relpath(out_file, ROOT), size=size.round(3).tolist(),
                tris=tris, verts=int(len(allP)))


def main():
    only = None
    if "--only" in sys.argv:
        only = set(sys.argv[sys.argv.index("--only") + 1].split(","))
    cat_file = f"{ROOT}/assets/catalog/normalized.json"
    catalog = json.load(open(cat_file)) if (only and os.path.exists(cat_file)) else {}
    for src in sources():
        if only and src["name"] not in only:
            continue
        if not os.path.exists(src["raw"]):
            print("MISSING", src["raw"])
            continue
        try:
            info = write_asset(src, extract(src))
        except Exception as e:  # noqa
            print("FAIL", src["name"], repr(e))
            continue
        catalog[src["name"]] = info
        s = info["size"]
        print(f"{src['cat']:10s} {src['name']:32s} {s[0]:6.2f}x{s[1]:6.2f}x{s[2]:6.2f} m  tris={info['tris']}", flush=True)
    json.dump(catalog, open(cat_file, "w"), indent=1)


if __name__ == "__main__":
    main()
