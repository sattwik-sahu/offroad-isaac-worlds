"""Generate one off-road world (USD layer stack + nav metadata) from a YAML config.

Run:  source tools/usd_env.sh; kpy tools/generate_world.py configs/w2_woodland_dry.yaml [--seed N]

Output  worlds/<name>/
  <name>.usda            root: defaultPrim /World, mpu=1, Z-up, sublayers below, renderSettings metadata
  physics.usda           PhysicsScene, physics materials, boundary walls
  lighting.usda          sun, HDRI dome, (cloud-shadow rig)
  terrain.usdc           8x8 chunked triangle-mesh terrain, static colliders, per-face physics materials
  skirt.usdc             visual-only outer ring (+ decorative far trees)
  obstacles.usdc         static instanceable references (trees, shrubs, rocks, logs) with proxy colliders
  debris_dynamic.usda    rigid-body branches / loose stones (pre-settled by tools/settle_debris.py)
  groundcover.usdc       chunked PointInstancers (grass, ferns, litter, pebbles) - no physics
  textures/              splat map, baked fallback albedo, cloud mask
  nav/metadata.json      spawn, goals, routes, counts;   nav/cost_map.png, nav/routes.png
"""
import argparse
import heapq  # noqa: F401  (kept for small fallbacks)
import json
import math
import os
import sys
import time

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from noise import NoiseField, smoothstep, stable_hash  # noqa: E402
from terrain import TerrainModel  # noqa: E402

from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt, PhysxSchema  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
# source asset packs (NVIDIA Vegetation pack, Megascans kit, downloaded CC0 sets); override with OFFROAD_ASSET_ROOT
ASSETS = os.environ.get("OFFROAD_ASSET_ROOT", os.path.normpath(os.path.join(ROOT, "..", "..", "Assets")))
LIB = json.load(open(f"{ROOT}/assets/catalog/library.json"))

PHYS_MATERIALS = {  # static friction, dynamic friction, restitution
    "mud": (0.45, 0.35, 0.0), "wet_soil": (0.6, 0.5, 0.0), "soil": (0.65, 0.55, 0.0),
    "dry_soil": (0.7, 0.6, 0.0), "sand": (0.55, 0.45, 0.0), "gravel": (0.65, 0.55, 0.05),
    "grass": (0.55, 0.45, 0.0), "rock": (0.8, 0.7, 0.1), "wood": (0.6, 0.5, 0.1),
    # winter: packed/settled snow ~0.35 braking, 0.2-0.4 traction; smooth (glare) ice 0.05-0.19, design value ~0.1
    "snow": (0.35, 0.28, 0.0), "ice": (0.10, 0.07, 0.05),
}


from water import Water
from negative_obstacles import NegativeObstacles  # noqa: E402
try:                      # optional, private module (third-party character models are not distributed)
    from easter_eggs import EasterEggs  # noqa: E402
except ImportError:       # pragma: no cover
    EasterEggs = None


def log(*a):
    print("[gen]", *a, flush=True)


# ================================================================================================
# helpers
# ================================================================================================
def rel(path, layer_file):
    return os.path.relpath(path, os.path.dirname(layer_file))


def quat_from_matrix(R):
    q = Gf.Matrix3d(*R.T.ravel().tolist()).ExtractRotation().GetQuat()  # Gf uses row vectors
    return q


def align_z_to(nrm):
    """Rotation matrix (column-vector convention) taking +Z to nrm."""
    z = np.array([0, 0, 1.0])
    v = np.cross(z, nrm)
    c = float(np.dot(z, nrm))
    if np.linalg.norm(v) < 1e-8:
        return np.eye(3)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * (1 / (1 + c))


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def mat_to_quatf(R):
    m = Gf.Matrix4d(1.0)
    m.SetRotateOnly(Gf.Matrix3d(*R.T.ravel().tolist()))
    q = m.ExtractRotationQuat()
    return Gf.Quatf(float(q.GetReal()), Gf.Vec3f(*[float(v) for v in q.GetImaginary()]))


def mat_to_quath(R):
    q = mat_to_quatf(R)
    return Gf.Quath(q.GetReal(), Gf.Vec3h(*q.GetImaginary()))


# ================================================================================================
# textures for the terrain material
# ================================================================================================
def resolve_surface_textures(tex_id):
    """'ph:<id>' (Poly Haven 2K jpg) or 'ms:<id>' (Megascans, downscaled to 2K copy). Returns dict of paths."""
    kind, aid = tex_id.split(":")
    if kind == "ph":
        d = f"{ASSETS}/External_CC0/textures/{aid}"
        f = lambda key: next((os.path.join(d, x) for x in sorted(os.listdir(d)) if f"_{key}_" in x), None)  # noqa
        return {"albedo": f("diff") or f("diffuse") or f("col"), "normal": f("nor_gl"), "rough": f("rough")}
    src = f"{ASSETS}/wakawaka/south_african_slate_quarry_high/{aid}"
    out = {}
    for key, pat in (("albedo", ("Albedo", "BaseColor")), ("normal", ("Normal",)), ("rough", ("Roughness",))):
        cand = [x for x in os.listdir(src) if any(f"_{p}." in x for p in pat)]
        dst = f"{ROOT}/assets/textures/{aid}/{aid}_{key}_2048.jpg"
        if not os.path.exists(dst):
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            im = Image.open(os.path.join(src, cand[0]))
            im.draft("RGB", (2048, 2048))
            im.convert("RGB").resize((2048, 2048), Image.LANCZOS).save(dst, quality=92)
        out[key] = dst
    return out


def mean_color(path):
    im = Image.open(path)
    im.draft("RGB", (64, 64))
    return np.asarray(im.convert("RGB").resize((32, 32)), float).reshape(-1, 3).mean(0) / 255.0


def author_water_material(st, layer_path, wcfg, frozen, tex):
    """Ice: clear "black ice" OmniPBR (dark, mirror-glossy, translucent, cracks / bubbles / snow dust). Open water: dark, glossy OmniPBR with ripple normals.

    Murky ponds and puddles read as dark mirrors: almost no light comes back from the turbid water column, and
    the surface reflects sky and banks with a Fresnel F0 of ~0.02 (OmniPBR specular_level 0.25). A transmissive
    (glass) material renders as a flat grey sheet under an overcast sky, so it is not used.
    """
    mp = "/World/Water/Looks/" + ("Ice" if frozen else "Water")
    if st.GetPrimAtPath(mp):
        st.RemovePrim(mp)
    mat = UsdShade.Material.Define(st, mp)
    sh = UsdShade.Shader.Define(st, mp + "/Shader")
    sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    sh.SetSourceAsset("OmniPBR.mdl", "mdl")
    sh.SetSourceAssetSubIdentifier("OmniPBR", "mdl")

    def tin(name, p_, cs):
        a = sh.CreateInput(name, Sdf.ValueTypeNames.Asset)
        a.Set(Sdf.AssetPath(rel(p_, layer_path)))
        a.GetAttr().SetColorSpace(cs)
    if frozen:
        tin("diffuse_texture", tex["ice_albedo"], "sRGB")
        tin("reflectionroughness_texture", tex["ice_rough"], "raw")
        sh.CreateInput("reflection_roughness_texture_influence", Sdf.ValueTypeNames.Float).Set(1.0)
        tin("normalmap_texture", tex["ice_normal"], "raw")
        sh.CreateInput("bump_factor", Sdf.ValueTypeNames.Float).Set(0.5)
        sh.CreateInput("specular_level", Sdf.ValueTypeNames.Float).Set(0.6)
        # translucent: the dark pond bed shows through the clear ice
        sh.CreateInput("enable_opacity", Sdf.ValueTypeNames.Bool).Set(True)
        sh.CreateInput("opacity_constant", Sdf.ValueTypeNames.Float).Set(float(wcfg.get("ice_opacity", 0.72)))
        sh.CreateInput("opacity_threshold", Sdf.ValueTypeNames.Float).Set(0.0)
    else:
        col = np.array(wcfg.get("color", [0.45, 0.42, 0.33]), float)
        body = col / col.max() * float(wcfg.get("darkness", 0.06))     # turbid body colour, very dark
        sh.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*body.tolist()))
        sh.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(0.03)
        sh.CreateInput("metallic_constant", Sdf.ValueTypeNames.Float).Set(0.0)
        sh.CreateInput("specular_level", Sdf.ValueTypeNames.Float).Set(0.25)
        tin("normalmap_texture", tex["ripple_normal"], "raw")
        sh.CreateInput("bump_factor", Sdf.ValueTypeNames.Float).Set(0.35)
    o = sh.CreateOutput("out", Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput("mdl").ConnectToSource(o)
    return mat


# ================================================================================================
class World:
    def __init__(self, cfg, seed=None):
        self.cfg = cfg
        self.name = cfg["name"]
        self.seed = seed if seed is not None else cfg["seed"]
        self.rng = np.random.default_rng(self.seed)
        self.nf = NoiseField(self.seed + 1000)
        self.out = f"{ROOT}/worlds/{self.name}"
        os.makedirs(f"{self.out}/textures", exist_ok=True)
        os.makedirs(f"{self.out}/nav", exist_ok=True)
        self.half = cfg["terrain"].get("size", 200.0) / 2
        self.counts = {}
        self.instances = []  # dicts for obstacles (static)
        self.debris = []
        self.groundcover = []

    # --------------------------------------------------------------------------------------------
    def build_terrain(self):
        t0 = time.time()
        sp = self.cfg["spawn"]
        pads = [(g[0], g[1], 6.0, 5.0) for g in self.cfg.get("goals", [])] if self.cfg.get("flatten_goals") else []
        self.tm = TerrainModel(self.cfg["terrain"], self.seed)
        self.xs, self.H, self.wet = self.tm.build(sp["xy"], sp["size"], pads)
        self.slope = self.tm.slope_deg()
        self.curv = self.tm.curvature()
        n = len(self.xs)
        self.X, self.Y = np.meshgrid(self.xs, self.xs, indexing="xy")
        log(f"terrain {n}x{n} in {time.time()-t0:.1f}s  h=[{self.H.min():.2f},{self.H.max():.2f}] "
            f"slope p50={np.percentile(self.slope,50):.1f} p95={np.percentile(self.slope,95):.1f}")

    # --------------------------------------------------------------------------------------------
    def mask(self, spec, X, Y, slope=None, wet=None, curv=None, height=None):
        """Generic environmental mask from a dict: noise / slope / wet / curvature / height terms (product)."""
        m = np.ones(np.shape(X))
        if spec is None:
            return m
        if "noise" in spec:
            ns = spec["noise"]
            v = self.nf.fbm(ns.get("key", "m"), X, Y, ns["scale"], octaves=ns.get("octaves", 4))
            m = m * smoothstep(ns.get("lo", -0.3), ns.get("hi", 0.3), v)
        for key, field in (("slope", slope), ("wet", wet), ("curv", curv), ("height", height)):
            if key in spec and field is not None:
                lo, hi = spec[key][:2]
                inv = len(spec[key]) > 2 and spec[key][2] < 0
                s = smoothstep(lo, hi, field)
                m = m * ((1 - s) if inv else s)
        return m

    def build_surfaces(self):
        """4 render layers -> splat map (RGBA) + per-face physics class."""
        S = self.cfg["surfaces"]
        assert len(S) == 4
        n = len(self.xs)
        hnorm = (self.H - self.H.min()) / (np.ptp(self.H) + 1e-9)
        W = []
        for k, s in enumerate(S):
            w = s.get("base", 1.0) * self.mask(s.get("rule"), self.X, self.Y, self.slope, self.wet,
                                                 self.curv, hnorm)
            if k > 0:
                # irregular breakup so boundaries aren't contour-aligned
                w = w * (0.75 + 0.5 * (0.5 + 0.5 * self.nf.fbm(f"surfbreak{k}", self.X, self.Y, 9.0, octaves=3)))
            W.append(w)
        W = np.stack(W, -1)
        sl_ = (self.cfg.get("water") or {}).get("shore_layer")
        if sl_ is not None and self.water.bodies:
            W[..., sl_] += 4.0 * self.water.shore
        sand = getattr(getattr(self, 'eggs', None), 'sand', None)
        if sand is not None and sand.any():
            W[..., int(self.cfg.get('easter_eggs', {}).get('sand_layer', 2))] += 8.0 * sand
        W[..., 0] = np.maximum(W[..., 0], 1e-3)
        W /= W.sum(-1, keepdims=True)
        self.surface_w = W
        # splat map texture (2048^2 over the map, flipped so v=0 is y=-half)
        res = self.cfg.get("splat_res", 2048)
        zoom = res / n
        Wi = np.stack([ndimage.zoom(W[..., k], zoom, order=1) for k in range(4)], -1)
        img = (np.clip(Wi, 0, 1) * 255).astype(np.uint8)
        self.splat_path = f"{self.out}/textures/splat.png"
        Image.fromarray(img[::-1], "RGBA").save(self.splat_path)
        # textures + fallback albedo
        self.surface_tex = [resolve_surface_textures(s["tex"]) for s in S]
        cols = np.array([mean_color(t["albedo"]) * s.get("tint", 1.0) for t, s in zip(self.surface_tex, S)])
        alb = np.einsum("ijk,kc->ijc", Wi, cols)
        alb *= 1.0 - 0.45 * self.cfg.get("wetness", 0.0) * np.einsum(
            "ijk,k->ij", Wi, np.array([s.get("wet", 1.0) for s in S]))[..., None]
        self.fallback_path = f"{self.out}/textures/albedo_fallback.jpg"
        Image.fromarray((np.clip(alb, 0, 1) * 255).astype(np.uint8)[::-1]).save(self.fallback_path, quality=90)
        self.surface_phys = [s["phys"] for s in S]
        cover = (W.reshape(-1, 4).argmax(1)[:, None] == np.arange(4)).mean(0)
        log("surfaces", {s["name"]: round(float(c), 3) for s, c in zip(S, cover)})
        self.counts["surface_fraction"] = {s["name"]: round(float(c), 3) for s, c in zip(S, cover)}

    # --------------------------------------------------------------------------------------------
    def plan_routes(self):
        """Natural (least-cost) routes from spawn to goals on a slope/noise cost grid -> corridor mask."""
        c = 1.0
        n1 = int(2 * self.half / c) + 1
        x1 = np.linspace(-self.half, self.half, n1)
        X1, Y1 = np.meshgrid(x1, x1, indexing="xy")
        sl = self.tm.grid_sample(self.slope, X1, Y1)
        rc = self.cfg.get("routes", {})
        cost = 1.0 + (sl / rc.get("slope_ref", 12.0)) ** 2 * 4
        cost += rc.get("noise_cost", 2.0) * (0.5 + 0.5 * self.nf.fbm("routecost", X1, Y1, 25.0, octaves=3))
        cost[sl > rc.get("max_slope", 28.0)] = 1e4
        pond = self.tm.grid_sample(self.water.pond_mask().astype(float), X1, Y1) > 0.2
        cost[pond] = 1e4
        sx, sy = self.cfg["spawn"]["xy"]
        paths = []
        dist, pred = self._grid_dijkstra(cost, c, x1, (sx, sy))
        for g in self.cfg["goals"]:
            paths.append(self._backtrack(pred, x1, g))
        self.route_paths = paths
        # corridor distance field at terrain resolution
        n = len(self.xs)
        mask = np.zeros((n, n), bool)
        for p in paths:
            for (x, y) in p:
                i = int(round((x + self.half) / self.tm.res))
                j = int(round((y + self.half) / self.tm.res))
                mask[min(j, n - 1), min(i, n - 1)] = True
        self.route_dist = ndimage.distance_transform_edt(~mask) * self.tm.res
        wmin, wmax = rc.get("width", [3.0, 6.0])
        wfield = wmin + (wmax - wmin) * (0.5 + 0.5 * self.nf.fbm("corrwidth", self.X, self.Y, 30.0, octaves=2))
        self.corridor = 1.0 - smoothstep(0.5 * wfield, 0.5 * wfield + 2.0, self.route_dist)  # 1 inside corridor
        log(f"routes: {len(paths)} paths, lengths(m) = {[int(self._path_len(p)) for p in paths]}")

    @staticmethod
    def _path_len(p):
        p = np.asarray(p)
        return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0

    def _grid_dijkstra(self, cost, cell, x1, start, blocked=None):
        n = cost.shape[0]
        rows, cols, vals = [], [], []
        for di, dj in ((0, 1), (1, 0), (1, 1), (1, -1)):  # di: row (y) offset, dj: col (x) offset
            J, I = np.meshgrid(np.arange(0, n - di), np.arange(max(0, -dj), n - max(0, dj)), indexing="ij")
            a = J * n + I
            b = (J + di) * n + (I + dj)
            ca = cost.ravel()[a.ravel()]
            cb = cost.ravel()[b.ravel()]
            d = cell * (math.sqrt(2) if di and dj else 1.0)
            w = 0.5 * (ca + cb) * d
            if blocked is not None:
                bad = blocked.ravel()[a.ravel()] | blocked.ravel()[b.ravel()]
                w = np.where(bad, 0, w)  # 0 weight => no edge in csr (explicit zeros removed)
            rows += [a.ravel(), b.ravel()]
            cols += [b.ravel(), a.ravel()]
            vals += [w, w]
        rows = np.concatenate(rows)
        cols = np.concatenate(cols)
        vals = np.concatenate(vals)
        keep = vals > 0
        G = csr_matrix((vals[keep], (rows[keep], cols[keep])), shape=(n * n, n * n))
        si = int(round((start[1] + self.half) / cell)) * n + int(round((start[0] + self.half) / cell))
        dist, pred = dijkstra(G, indices=si, return_predecessors=True)
        return dist, pred

    def _backtrack(self, pred, x1, goal, cell=1.0):
        n = len(x1)
        gi = int(round((goal[1] + self.half) / cell)) * n + int(round((goal[0] + self.half) / cell))
        path = []
        k = gi
        while k >= 0 and len(path) < 100000:
            path.append((x1[k % n], x1[k // n]))
            k = pred[k]
        return path[::-1]

    # --------------------------------------------------------------------------------------------
    def density_field(self, L, X, Y):
        """Relative density in [0,1] for a scatter layer at points (X, Y)."""
        sl = self.tm.grid_sample(self.slope, X, Y)
        wet = self.tm.grid_sample(self.wet, X, Y)
        cv = self.tm.grid_sample(self.curv, X, Y)
        hn = (self.tm.height_at(X, Y) - self.H.min()) / (np.ptp(self.H) + 1e-9)
        d = np.ones(np.shape(X))
        cl = L.get("clump")
        if cl:
            v = self.nf.fbm(f"clump_{L['name']}", X, Y, cl["scale"], octaves=cl.get("octaves", 4))
            d *= smoothstep(cl.get("lo", -0.2), cl.get("hi", 0.4), v) ** cl.get("power", 1.0)
            if cl.get("floor", 0) > 0:
                d = cl["floor"] + (1 - cl["floor"]) * d
        d *= self.mask(L.get("env"), X, Y, sl, wet, cv, hn)
        if "slope_max" in L:
            d *= 1 - smoothstep(L["slope_max"] - 5, L["slope_max"], sl)
        # nothing grows in the water (or on the ice); keep a margin from the shore
        if self.water.bodies:
            wm = L.get("water_margin", 0.6 if L.get("groundcover") else 1.5)
            d *= smoothstep(wm, wm + 1.0, self.tm.grid_sample(self.water.dist, X, Y))
        # nothing stands in a pothole / ditch (they stay visible as holes in the ground)
        if self.neg.items:
            nm = L.get("hole_margin", 0.3 if L.get("groundcover") else 1.2)
            d *= smoothstep(nm, nm + 0.8, self.tm.grid_sample(self.neg.dist, X, Y))
        # corridor & spawn exclusion
        corr = self.tm.grid_sample(self.corridor, X, Y)
        d *= 1 - corr * (1 - L.get("corridor_factor", 0.1))
        sx, sy = self.cfg["spawn"]["xy"]
        ss = self.cfg["spawn"]["size"] / 2 + L.get("spawn_margin", 2.0)
        insp = (np.abs(X - sx) < ss) & (np.abs(Y - sy) < ss)
        d = np.where(insp, 0.0, d)
        for g in self.cfg.get("goals", []):
            d = np.where(np.hypot(X - g[0], Y - g[1]) < L.get("goal_clear", 3.0), 0.0, d)
        # map border margin (inside walls)
        d = np.where((np.abs(X) > self.half - 1.0) | (np.abs(Y) > self.half - 1.0), 0.0, d)
        return np.clip(d, 0, 1)

    def pick_species(self, L, X, Y):
        names = list(L["species"].keys())
        w = np.array([L["species"][k] for k in names], float)
        patch = L.get("species_patch", 40.0)
        scores = np.stack([w[k] * np.exp(L.get("species_contrast", 2.5) *
                                         self.nf.fbm(f"sp_{L['name']}_{nm}", X, Y, patch, octaves=3))
                           for k, nm in enumerate(names)], -1)
        p = scores / scores.sum(-1, keepdims=True)
        u = self.rng.random(len(X))[:, None]
        return [names[i] for i in (p.cumsum(-1) < u).sum(-1).clip(0, len(names) - 1)]

    def scatter_layer(self, L, existing):
        """Variable-radius dart throwing driven by the density field. existing: list of (x, y, core_r)."""
        area_ha = (2 * self.half) ** 2 / 1e4
        target = int(L["density_per_ha"] * area_ha)
        ncand = max(target * L.get("oversample", 6), 2000)
        X = self.rng.uniform(-self.half, self.half, ncand)
        Y = self.rng.uniform(-self.half, self.half, ncand)
        d = self.density_field(L, X, Y)
        keep = self.rng.random(ncand) < d
        X, Y = X[keep], Y[keep]
        species = self.pick_species(L, X, Y)
        sc_lo_hi = L.get("scale")
        cell = 2.0
        grid = {}
        placed = []
        ex_pts = np.array([(e[0], e[1]) for e in existing]) if existing else np.zeros((0, 2))
        ex_r = np.array([e[2] for e in existing]) if existing else np.zeros(0)
        ex_tree = cKDTree(ex_pts) if len(ex_pts) else None
        maxr_ex = ex_r.max() if len(ex_r) else 0
        spacing = L.get("spacing", 1.0)
        for x, y, sp in zip(X, Y, species):
            if len(placed) >= target:
                break
            meta = LIB[sp]
            lo, hi = sc_lo_hi or self._reg_scale(sp)
            s = float(self.rng.uniform(lo, hi))
            fr = meta["radius"] * s  # footprint (canopy) radius
            core = (meta.get("trunk_r", meta["radius"]) * s) if meta["cls"] == "tree" else \
                (meta.get("core_r", 0.4 * meta["radius"]) * s) if meta["cls"] == "shrub_woody" else fr
            core = max(core, 0.05)
            sep = fr * spacing if meta["cls"] == "tree" else fr * spacing
            # cross-layer: keep cores apart
            if ex_tree is not None:
                idx = ex_tree.query_ball_point((x, y), core + maxr_ex + L.get("clearance", 0.3))
                if any(math.hypot(x - ex_pts[i, 0], y - ex_pts[i, 1]) < core + ex_r[i] + L.get("clearance", 0.3)
                       for i in idx):
                    continue
            # same-layer spacing
            gi, gj = int(x // cell), int(y // cell)
            rr = int(math.ceil((sep * 2 + 1) / cell))
            ok = True
            for a in range(gi - rr, gi + rr + 1):
                for b in range(gj - rr, gj + rr + 1):
                    for (px, py, psep) in grid.get((a, b), ()):
                        if math.hypot(x - px, y - py) < 0.5 * (sep + psep):
                            ok = False
                            break
                    if not ok:
                        break
                if not ok:
                    break
            if not ok:
                continue
            grid.setdefault((gi, gj), []).append((x, y, sep))
            placed.append(dict(x=float(x), y=float(y), name=sp, s=s, core=core, fr=fr))
        return placed

    @staticmethod
    def _reg_scale(name):
        from asset_registry import REGISTRY
        return REGISTRY[name].get("scale", (0.9, 1.1))

    # --------------------------------------------------------------------------------------------
    def pose(self, p, cls):
        """Terrain-aware transform: returns (translate, rotation 3x3, scale)."""
        meta = LIB[p["name"]]
        s = p["s"]
        x, y = p["x"], p["y"]
        yaw = self.rng.uniform(0, 2 * np.pi)
        if cls in ("tree", "shrub_solid", "shrub_woody", "shrub_soft"):
            r = max(meta.get("trunk_r", 0.15) * s, 0.1)
            a = np.linspace(0, 2 * np.pi, 8, endpoint=False)
            hr = self.tm.height_at(x + r * np.cos(a), y + r * np.sin(a))
            z = float(min(hr.min(), self.tm.height_at(x, y)))
            sink = 0.05 + 0.02 * float(self.tm.grid_sample(self.slope, x, y))  # deeper on slopes
            tilt = np.radians(self.rng.normal(0, 2.0 if cls == "tree" else 4.0))
            R = rot_z(yaw) @ rot_x(tilt)
            return (x, y, z - min(sink, 0.35)), R, s
        if cls in ("rock",):
            n = self.tm.normal_at(np.array([x]), np.array([y]), eps=max(0.3, meta["radius"] * s * 0.5))[0]
            R = align_z_to(n) @ rot_z(yaw) @ rot_x(np.radians(self.rng.normal(0, 6)))
            embed = self.rng.uniform(*self.cfg.get("rock_embed", (0.12, 0.35))) * meta["height"] * s
            z = float(self.tm.height_at(x, y))
            return (x, y, z - embed), R, s
        if cls == "log":
            sx, sy, sz = meta["size"]
            if sz > max(sx, sy):  # upright snag / stump
                z = float(min(self.tm.height_at(x + np.array([-.2, .2, 0, 0]), y + np.array([0, 0, -.2, .2])).min(),
                              self.tm.height_at(x, y)))
                return (x, y, z - 0.08), rot_z(yaw), s
            L = sx * s if sx >= sy else sy * s
            base_yaw = 0.0 if sx >= sy else np.pi / 2  # long axis along local X or Y
            d = np.array([np.cos(yaw + base_yaw), np.sin(yaw + base_yaw)])
            pts = np.linspace(-0.45, 0.45, 7)[:, None] * L * d[None, :] + np.array([x, y])
            hs = self.tm.height_at(pts[:, 0], pts[:, 1])
            pitch = math.atan2(hs[-1] - hs[0], 0.9 * L)
            line = hs[0] + (hs[-1] - hs[0]) * np.linspace(0, 1, 7)
            dev = float((line - hs).max())  # >0 where terrain is below the straight line (log would bridge)
            sink = 0.2 * meta["height"] * s + max(0.0, -float((line - hs).min())) * 0.5
            z = float(hs.mean()) - sink + max(dev, 0) * 0.5
            n = self.tm.normal_at(np.array([x]), np.array([y]), eps=0.5)[0]
            roll = math.atan2(-np.dot(n[:2], np.array([-d[1], d[0]])), n[2])
            R = rot_z(yaw) @ rot_y(-pitch) @ rot_x(roll)
            return (x, y, z), R, s
        if cls == "debris":
            z = float(self.tm.height_at(x, y))
            R = rot_z(yaw) @ rot_x(self.rng.uniform(-0.3, 0.3))
            return (x, y, z + meta["height"] * s * 0.5 + 0.05), R, s
        # ground cover
        n = self.tm.normal_at(np.array([x]), np.array([y]))[0]
        R = align_z_to(n) @ rot_z(yaw)
        return (x, y, float(self.tm.height_at(x, y)) - 0.01), R, s

    def is_dynamic(self, name, cls, s):
        """Movable objects get rigid bodies: small debris, fallen logs/branches, loose rocks < dyn_rock_max m.
        Trees, stumps/snags, root plates and boulders stay static (anchored in the ground)."""
        dc = self.cfg.get("dynamic", {})
        meta = LIB[name]
        if cls == "debris":
            return True
        if cls == "log" and dc.get("logs", True):
            sx, sy, sz = meta["size"]
            rooted = any(k in name for k in ("stump", "root"))
            return not rooted and sz <= max(sx, sy)
        if cls == "rock":
            return max(meta["size"]) * s < dc.get("rock_max_m", 0.6)
        return False

    def scatter_all(self):
        existing = []
        for L in self.cfg["layers"]:
            t0 = time.time()
            if L.get("groundcover"):
                self.scatter_groundcover(L, existing)
                log(f"layer {L['name']:14s} groundcover {self.counts[L['name']]:6d}  ({time.time()-t0:.1f}s)")
                continue
            placed = self.scatter_layer(L, existing)
            for p in placed:
                cls = LIB[p["name"]]["cls"]
                t, R, s = self.pose(p, cls)
                rec = dict(name=p["name"], cls=cls, t=t, R=R, s=s, layer=L["name"], core=p["core"], fr=p["fr"])
                if self.is_dynamic(p["name"], cls, s):
                    rec["dynamic"] = True
                    if cls != "debris":  # logs / loose rocks: lift clear of the ground, PhysX settles them
                        meta = LIB[p["name"]]
                        lift = (0.35 if cls == "rock" else 0.25) * meta["height"] * s + 0.08
                        rec["t"] = (t[0], t[1], t[2] + lift)
                        existing.append((p["x"], p["y"], p["core"] * L.get("core_mult", 1.0)))
                    self.debris.append(rec)
                else:
                    self.instances.append(rec)
                    existing.append((p["x"], p["y"], p["core"] * L.get("core_mult", 1.0)))
            self.counts[L["name"]] = len(placed)
            log(f"layer {L['name']:14s} placed {len(placed):6d}  ({time.time()-t0:.1f}s)")
        self.static_cores = existing
        # canopy cover: fraction of the map under tree crowns (union of crown discs, 0.5 m raster)
        g = np.arange(-self.half, self.half, 0.5) + 0.25
        GX, GY = np.meshgrid(g, g, indexing="xy")
        cov = np.zeros(GX.shape, bool)
        trees = [r for r in self.instances if r["cls"] == "tree"]
        for r in trees:
            x, y = r["t"][0], r["t"][1]
            rr = r["fr"] * 0.85  # crowns are not full discs
            i0, i1 = int((x - rr + self.half) / 0.5), int((x + rr + self.half) / 0.5) + 1
            j0, j1 = int((y - rr + self.half) / 0.5), int((y + rr + self.half) / 0.5) + 1
            sl = (slice(max(j0, 0), j1), slice(max(i0, 0), i1))
            cov[sl] |= (GX[sl] - x) ** 2 + (GY[sl] - y) ** 2 < rr * rr
        area_ha = (2 * self.half) ** 2 / 1e4
        self.counts["canopy_cover_pct"] = round(100 * float(cov.mean()), 1)
        self.counts["trees_per_ha"] = round(len(trees) / area_ha, 1)
        log(f"canopy cover {self.counts['canopy_cover_pct']} %, {self.counts['trees_per_ha']} trees/ha")

    def scatter_groundcover(self, L, existing):
        area = (2 * self.half) ** 2
        n_target = int(L["density_per_100m2"] * area / 100)
        ncand = int(n_target * L.get("oversample", 3))
        X = self.rng.uniform(-self.half, self.half, ncand)
        Y = self.rng.uniform(-self.half, self.half, ncand)
        d = self.density_field(L, X, Y)
        keep = self.rng.random(ncand) < d
        X, Y = X[keep][:n_target], Y[keep][:n_target]
        if existing and L.get("avoid_cores", True):
            ex = np.array([(e[0], e[1]) for e in existing])
            er = np.array([e[2] for e in existing])
            dd, ii = cKDTree(ex).query(np.c_[X, Y])
            ok = dd > er[ii] * 0.9
            X, Y = X[ok], Y[ok]
        sp = self.pick_species(L, X, Y)
        for x, y, nm in zip(X, Y, sp):
            lo, hi = L.get("scale") or self._reg_scale(nm)
            s = float(self.rng.uniform(lo, hi))
            t, R, s = self.pose(dict(x=x, y=y, name=nm, s=s), "groundcover")
            self.groundcover.append(dict(name=nm, t=t, R=R, s=s))
        self.counts[L["name"]] = len(X)

    # --------------------------------------------------------------------------------------------
    def verify_routes(self, robot_radius=0.4, cell=0.5):
        """Occupancy (static colliders + slope) A*/Dijkstra check spawn->goals; clears blockers if needed."""
        n = int(2 * self.half / cell) + 1
        x1 = np.linspace(-self.half, self.half, n)
        X1, Y1 = np.meshgrid(x1, x1, indexing="xy")
        occ = np.zeros((n, n), bool)
        for k, inst in enumerate(self.instances + [d for d in self.debris if d["cls"] in ("log", "rock")]):
            if inst["cls"] == "shrub_soft":
                continue
            r = inst["core"] + robot_radius
            x, y = inst["t"][0], inst["t"][1]
            i0, i1 = int((x - r + self.half) / cell), int((x + r + self.half) / cell) + 1
            j0, j1 = int((y - r + self.half) / cell), int((y + r + self.half) / cell) + 1
            sub = (X1[max(j0, 0):j1, max(i0, 0):i1] - x) ** 2 + (Y1[max(j0, 0):j1, max(i0, 0):i1] - y) ** 2 < r * r
            occ[max(j0, 0):j1, max(i0, 0):i1] |= sub
        sl = self.tm.grid_sample(self.slope, X1, Y1)
        steep = sl > self.cfg.get("routes", {}).get("verify_max_slope", 30.0)
        occ |= self.tm.grid_sample(self.water.pond_mask().astype(float), X1, Y1) > 0.2  # open water: keep out
        if self.neg.items:                                                                   # holes / ditches
            occ |= self.neg.occupied(X1, Y1)
        cost = 1.0 + (sl / 15.0) ** 2
        sx, sy = self.cfg["spawn"]["xy"]
        self.occ, self.steep, self.cell1 = occ, steep, cell
        dist, pred = self._grid_dijkstra(cost, cell, x1, (sx, sy), blocked=occ | steep)
        results = []
        for g in self.cfg["goals"]:
            gi = int(round((g[1] + self.half) / cell)) * n + int(round((g[0] + self.half) / cell))
            ok = np.isfinite(dist[gi])
            if not ok:
                # find path ignoring obstacles (still respecting slope) and remove obstacles on it
                d2, p2 = self._grid_dijkstra(cost, cell, x1, (sx, sy), blocked=steep)
                if not np.isfinite(d2[gi]):
                    # goal unreachable because of terrain alone -> move it to the nearest reachable cell (<= 15 m)
                    reach = np.isfinite(d2).reshape(n, n) & ~occ
                    dd = np.hypot(X1 - g[0], Y1 - g[1])
                    dd[~reach] = np.inf
                    j, i = np.unravel_index(np.argmin(dd), dd.shape)
                    if not np.isfinite(dd[j, i]) or dd[j, i] > 15.0:
                        raise RuntimeError(f"goal {g} unreachable from spawn (terrain); move it in the config")
                    k = self.cfg["goals"].index(g)
                    self.cfg["goals"][k] = [float(X1[j, i]), float(Y1[j, i])]
                    self.counts.setdefault("goals_moved", []).append(dict(from_xy=list(g), to_xy=self.cfg["goals"][k]))
                    log(f"  goal {g}: unreachable on terrain -> moved {dd[j, i]:.1f} m to {self.cfg['goals'][k]}")
                    return self.verify_routes(robot_radius, cell)
                path = self._backtrack(p2, x1, g, cell)
                pts = np.array(path)
                tree = cKDTree(pts)
                removed = []
                for inst in list(self.instances):
                    if inst["cls"] in ("shrub_soft",):
                        continue
                    dd, _ = tree.query(inst["t"][:2])
                    if dd < inst["core"] + robot_radius + 0.3:
                        self.instances.remove(inst)
                        removed.append(inst["name"])
                log(f"  goal {g}: blocked -> removed {len(removed)} obstacles on corridor")
                if not removed:
                    raise RuntimeError(f"goal {g}: blocked but no obstacle to remove (check slope limits)")
                return self.verify_routes(robot_radius, cell)
            path = self._backtrack(pred, x1, g, cell)
            results.append(dict(goal=list(map(float, g)), reachable=bool(ok), path_len_m=round(self._path_len(path), 1),
                                straight_m=round(math.hypot(g[0] - sx, g[1] - sy), 1),
                                path=[[round(a, 2), round(b, 2)] for a, b in path[::4]]))
        self.route_check = results
        log("route check:", [(r["goal"], r["reachable"], r["path_len_m"]) for r in results])
        return results

    # --------------------------------------------------------------------------------------------
    def plan_tour(self, cell=0.5):
        """Camera path for the tour drive: least-cost path spawn -> goal that keeps >= ~1.5 m from anything a 1.7 m
        camera could clip (tree trunks and low crowns, shrubs taller than knee height, rocks, logs), then smoothed
        while keeping the clearance. Uses the longest route's goal."""
        n = int(2 * self.half / cell) + 1
        x1 = np.linspace(-self.half, self.half, n)
        X1, Y1 = np.meshgrid(x1, x1, indexing="xy")
        eggs = getattr(self, "eggs", None)

        def occ_rad(r):
            cls, meta = r["cls"], LIB.get(r["name"], {})
            hgt = meta.get("height", 1.0) * r["s"]
            if cls == "tree":
                return max(r["core"] + 0.6, min(0.45 * r["fr"], 2.5))
            if cls == "shrub_woody":
                return max(r["core"] + 0.3, 0.6 * r["fr"])
            if cls.startswith("shrub"):
                return 0.85 * r["fr"] if hgt >= 0.7 else None
            return r["core"] + 0.3 if hgt >= 0.35 else None

        def build_occ():
            occ = np.zeros((n, n), bool)
            for r in self.instances + [d for d in self.debris if d["cls"] in ("log", "rock")]:
                rad = occ_rad(r)
                if rad is None:
                    continue
                x, y = r["t"][0], r["t"][1]
                i0, i1 = int((x - rad + self.half) / cell), int((x + rad + self.half) / cell) + 1
                j0, j1 = int((y - rad + self.half) / cell), int((y + rad + self.half) / cell) + 1
                sl_ = (slice(max(j0, 0), j1), slice(max(i0, 0), i1))
                occ[sl_] |= (x1[None, sl_[1]] - x) ** 2 + (x1[sl_[0], None] - y) ** 2 < rad * rad
            vis = occ.copy()          # things that block the view (vegetation, rocks), for line-of-sight checks
            occ |= self.tm.grid_sample(self.water.pond_mask().astype(float), X1, Y1) > 0.2
            if self.neg.items:
                occ |= self.neg.occupied(X1, Y1)
            for (x, y, rad) in (eggs.blocks if eggs else []):   # keep the camera off the characters' footprints
                occ |= (X1 - x) ** 2 + (Y1 - y) ** 2 < rad * rad
            return occ, vis, ndimage.distance_transform_edt(~occ) * cell
        occ, vis_occ, clear = build_occ()
        sl = self.tm.grid_sample(self.slope, X1, Y1)
        goal_i = int(np.argmax([len(p) for p in self.route_paths]))
        g = self.cfg["goals"][goal_i]
        sx, sy = self.cfg["spawn"]["xy"]
        route = np.asarray(self.route_paths[goal_i], float)
        rd = np.r_[0, np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]

        def ij(q):
            return (int(np.clip(round((q[0] + self.half) / cell), 0, n - 1)),
                    int(np.clip(round((q[1] + self.half) / cell), 0, n - 1)))

        # viewpoints: one per character group, at a distance that frames it, with a clear line of sight,
        # as close to the planned route as possible; the tour visits them in route order
        vps = []
        for ei, e in enumerate(eggs.placed if eggs else []):
            if not e.get("view"):
                continue
            exy = np.asarray(e["xy"], float)
            if any(np.linalg.norm(exy - q[1]) < 9 for q in vps):
                continue
            if e.get("on_path"):
                best = exy
            else:
                D = float(np.clip(5.0 + 1.3 * e["height"], 7.0, 26.0))
                best, bs = None, 1e9
                for rr in (D, 0.8 * D, 1.25 * D, 1.5 * D):
                    for ang in np.radians(np.arange(0, 360, 10)):
                        q = exy + rr * np.array([math.cos(ang), math.sin(ang)])
                        i, j = ij(q)
                        if abs(q[0]) > self.half - 3 or abs(q[1]) > self.half - 3 or clear[j, i] < 1.6 or sl[j, i] > 20:
                            continue
                        ts_ = np.linspace(0, 1, 40)[:, None]
                        seg = q[None] + ts_ * (exy - q)[None]
                        seg = seg[np.linalg.norm(seg - exy, axis=1) > 0.35 * e["height"] + 1.5]
                        ii = np.clip(((seg[:, 0] + self.half) / cell).round().astype(int), 0, n - 1)
                        jj = np.clip(((seg[:, 1] + self.half) / cell).round().astype(int), 0, n - 1)
                        los = vis_occ[jj, ii].mean() if len(seg) else 0.0
                        dr = float(np.min(np.linalg.norm(route - q, axis=1)))
                        sc = dr + 0.3 * abs(rr - D) + 60.0 * los
                        if sc < bs:
                            best, bs = q, sc
                if best is None:
                    continue
            k = int(np.argmin(np.linalg.norm(route - best, axis=1)))
            vps.append((rd[k], best, e["kind"], ei))
        vps.sort(key=lambda a: a[0])
        # open a sight line from each viewpoint to its character: plants and rocks in a corridor between them are
        # removed (a natural glade), so the character is actually visible from the tour
        cut = 0
        for ei, e in enumerate(eggs.placed if eggs else []):
            for _, q, kind, vi in vps:
                if vi != ei or e.get("on_path"):
                    continue
                a_, b_ = np.asarray(q, float), np.asarray(e["xy"], float)
                ab = b_ - a_
                L2 = float(ab @ ab) + 1e-9

                def in_corr(r):
                    pnt = np.asarray(r["t"][:2], float)
                    u = float(np.clip((pnt - a_) @ ab / L2, 0, 1))
                    reach = 0.6 * r.get("fr", 0.0) if r.get("cls") == "tree" else 0.5 * r.get("fr", 0.5)
                    return np.linalg.norm(a_ + u * ab - pnt) < 1.6 + reach
                n0 = len(self.instances) + len(self.debris)
                self.instances = [r for r in self.instances if not in_corr(r)]
                self.debris = [r for r in self.debris if not in_corr(r)]
                self.groundcover = [r for r in self.groundcover
                                    if not (r.get("cls") in ("fern", "tallgrass") and in_corr(r))]
                cut += n0 - len(self.instances) - len(self.debris)
        if cut:
            occ, vis_occ, clear = build_occ()
            log(f"tour sight lines: removed {cut} plants/rocks")
        stops = [np.array([sx, sy], float)] + [v[1] for v in vps] + [np.asarray(g, float)]
        legs = []
        for a_, b_ in zip(stops[:-1], stops[1:]):
            leg = None
            for need in (1.6, 1.2, 0.8, 0.5):
                cost = 1.0 + (sl / 15.0) ** 2 + 25.0 * np.exp(-(clear / 2.0) ** 2)
                blocked = (clear < need) | (sl > 25)
                for q, r_ in ((a_, 6), (b_, 3)):
                    i, j = ij(q)
                    blocked[max(j - r_, 0):j + r_ + 1, max(i - r_, 0):i + r_ + 1] = False
                dist, pred = self._grid_dijkstra(cost, cell, x1, tuple(a_), blocked=blocked)
                bi, bj = ij(b_)
                if np.isfinite(dist[bj * n + bi]):
                    leg = np.asarray(self._backtrack(pred, x1, tuple(b_), cell), float)
                    break
            if leg is None:
                log(f"tour leg {a_.round(1)} -> {b_.round(1)}: no clear path, straight line")
                leg = np.array([a_, b_])
            elif need < 1.6:
                log(f"tour leg {a_.round(1)} -> {b_.round(1)}: clearance relaxed to {need} m")
            legs.append(leg if not legs else leg[1:])
        path = np.vstack(legs)
        self.tour_stops = [dict(kind=v[2], egg=int(v[3]), xy=[float(v[1][0]), float(v[1][1])]) for v in vps]
        log(f"tour viewpoints: {[v[2] for v in vps]}")
        # resample 0.5 m, smooth (sigma 2.5 m) but fall back to the raw path where smoothing loses clearance
        d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        s_ = np.arange(0, d[-1], 0.5)
        raw = np.c_[np.interp(s_, d, path[:, 0]), np.interp(s_, d, path[:, 1])]

        def clr(q):
            i = np.clip(((q[:, 0] + self.half) / cell).round().astype(int), 0, n - 1)
            j = np.clip(((q[:, 1] + self.half) / cell).round().astype(int), 0, n - 1)
            return clear[j, i]
        sm = raw.copy()
        for sig in (5, 3, 2):
            cand = np.c_[ndimage.gaussian_filter1d(raw[:, 0], sig, mode="nearest"),
                         ndimage.gaussian_filter1d(raw[:, 1], sig, mode="nearest")]
            ok = clr(cand) >= np.minimum(clr(raw), 1.4) - 1e-6
            sm = np.where(ok[:, None], cand, sm)
            raw = sm
        sm = np.c_[ndimage.gaussian_filter1d(sm[:, 0], 1.5, mode="nearest"), ndimage.gaussian_filter1d(sm[:, 1], 1.5, mode="nearest")]
        # anything the camera would still brush (dense worlds, where clearance had to be relaxed) is cleared
        # from the drive line, like a faint game trail
        drop = set()
        for k, r in enumerate(self.instances + self.debris):
            rad = occ_rad(r) if r["cls"] in ("tree", "log", "rock") or r["cls"].startswith("shrub") else None
            if rad is None:
                continue
            dmin = float(np.min(np.hypot(sm[:, 0] - r["t"][0], sm[:, 1] - r["t"][1])))
            if dmin < rad + 0.7:
                drop.add(id(r))
        if drop:
            self.instances = [r for r in self.instances if id(r) not in drop]
            self.debris = [r for r in self.debris if id(r) not in drop]
            occ, vis_occ, clear = build_occ()
            log(f"tour drive line: removed {len(drop)} plants/rocks the camera would brush")
        self.tour_path = sm[::2]
        c_ = clr(sm)
        kmin = int(np.argmin(c_))
        q = sm[kmin]
        why = ("pond" if self.water.pond_mask()[int((q[1] + self.half) / self.tm.res), int((q[0] + self.half) / self.tm.res)]
               else "character" if any(math.hypot(q[0] - x, q[1] - y) < r for x, y, r in (eggs.blocks if eggs else []))
               else "vegetation/rock")
        log(f"tour path min clearance at {q.round(1)} ({why})")
        log(f"tour path to goal {goal_i}: {d[-1]:.0f} m, clearance min {c_.min():.1f} m, p10 {np.percentile(c_, 10):.1f} m")

    # ================================================================================================
    # USD writing
    # ================================================================================================
    def _new_layer(self, fname):
        path = f"{self.out}/{fname}"
        if os.path.exists(path):
            os.remove(path)
        st = Usd.Stage.CreateNew(path)
        UsdGeom.SetStageMetersPerUnit(st, 1.0)
        UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
        UsdPhysics.SetStageKilogramsPerUnit(st, 1.0)
        w = st.OverridePrim("/World")
        st.SetDefaultPrim(w)
        return st, path

    def write_physics(self):
        st, path = self._new_layer("physics.usda")
        UsdGeom.Xform.Define(st, "/World")
        scene = UsdPhysics.Scene.Define(st, "/World/PhysicsScene")
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
        scene.CreateGravityMagnitudeAttr(9.81)
        px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
        px.CreateEnableCCDAttr(True)
        px.CreateEnableStabilizationAttr(True)
        px.CreateEnableGPUDynamicsAttr(True)
        px.CreateBroadphaseTypeAttr("GPU")
        px.CreateSolverTypeAttr("TGS")
        px.CreateTimeStepsPerSecondAttr(60)
        px.CreateGpuMaxRigidContactCountAttr(1024 * 1024)
        px.CreateGpuMaxRigidPatchCountAttr(160 * 1024)
        px.CreateGpuFoundLostPairsCapacityAttr(256 * 1024)
        UsdGeom.Scope.Define(st, "/World/PhysicsMaterials")
        for k, (sf, df, rs) in PHYS_MATERIALS.items():
            m = UsdShade.Material.Define(st, f"/World/PhysicsMaterials/{k}")
            api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
            api.CreateStaticFrictionAttr(sf)
            api.CreateDynamicFrictionAttr(df)
            api.CreateRestitutionAttr(rs)
            pm = PhysxSchema.PhysxMaterialAPI.Apply(m.GetPrim())
            pm.CreateFrictionCombineModeAttr("average")
            pm.CreateRestitutionCombineModeAttr("average")
        # boundary walls (invisible, collision only)
        UsdGeom.Scope.Define(st, "/World/Boundary")
        zlo, zhi = float(self.H.min()) - 5, float(self.H.max()) + 4
        h = zhi - zlo
        for nm, (cx, cy, sx, sy) in {"N": (0, self.half + 0.5, self.half * 2 + 2, 1), "S": (0, -self.half - 0.5, self.half * 2 + 2, 1),
                                     "E": (self.half + 0.5, 0, 1, self.half * 2 + 2), "W": (-self.half - 0.5, 0, 1, self.half * 2 + 2)}.items():
            c = UsdGeom.Cube.Define(st, f"/World/Boundary/Wall_{nm}")
            c.CreateSizeAttr(1.0)
            c.CreatePurposeAttr(UsdGeom.Tokens.guide)
            xf = UsdGeom.Xformable(c)
            xf.AddTranslateOp().Set(Gf.Vec3d(cx, cy, zlo + h / 2))
            xf.AddScaleOp().Set(Gf.Vec3f(sx, sy, h))
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        st.GetRootLayer().Save()
        return path

    def write_water(self):
        """Flat water (dark glossy OmniPBR, no collision) or ice (OmniPBR + static collider, 'ice' friction) surfaces."""
        st, path = self._new_layer("water.usda")
        UsdGeom.Xform.Define(st, "/World")
        UsdGeom.Scope.Define(st, "/World/Water")
        wb = self.water.bodies
        self.counts["water"] = {k: v for k, v in self.water.summary().items() if k != "bodies"}
        if not wb:
            st.GetRootLayer().Save()
            return path
        tex = Water.textures(f"{ROOT}/assets/textures/water")
        frozen = self.water.frozen
        mat = author_water_material(st, path, self.cfg["water"], frozen, tex)
        res, tile = self.tm.res, (8.0 if frozen else 5.0)
        for k, b in enumerate(wb):
            # smooth polar mesh: centre + rings scaled to the outline (dn = 1.06, just outside the waterline, so the
            # rim tucks under the bank and the visible edge is the smooth terrain / water intersection)
            th, rb = self.water.outline(b, 1.06, 144 if b["kind"] == "pond" else 72)
            fr = np.r_[np.linspace(0.12, 0.8, 6), np.linspace(0.86, 1.0, 4)]
            cx, cy = b["xy"]
            z = b["level_exact"] + (0.004 if frozen else 0.0)
            ring_xy = [np.c_[cx + np.cos(th) * rb * f, cy + np.sin(th) * rb * f] for f in fr]
            P = np.vstack([[cx, cy]] + ring_xy)
            P = np.c_[P, np.full(len(P), z)].astype(np.float32)
            nt = len(th)
            F = [[0, 1 + i, 1 + (i + 1) % nt] for i in range(nt)]
            for r in range(len(fr) - 1):
                o0, o1 = 1 + r * nt, 1 + (r + 1) * nt
                for i in range(nt):
                    i2 = (i + 1) % nt
                    F += [[o0 + i, o1 + i, o1 + i2], [o0 + i, o1 + i2, o0 + i2]]
            F = np.array(F, np.int64)
            nm = f"{b['kind'].capitalize()}_{k}"
            mesh = UsdGeom.Mesh.Define(st, f"/World/Water/{nm}")
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(P))
            mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(F), 3, np.int32)))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(F.ravel().astype(np.int32)))
            mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.tile(np.float32([0, 0, 1]), (len(P), 1))))
            mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
            mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
                Vt.Vec2fArray.FromNumpy((P[:, :2] / tile).astype(np.float32)))
            mesh.CreateExtentAttr([Gf.Vec3f(*P.min(0).tolist()), Gf.Vec3f(*P.max(0).tolist())])
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
            pr = mesh.GetPrim()
            pr.SetCustomDataByKey("offroad:kind", b["kind"])
            pr.SetCustomDataByKey("offroad:max_depth_m", float(b["max_depth"]))
            if frozen:
                UsdPhysics.CollisionAPI.Apply(pr)
                UsdPhysics.MeshCollisionAPI.Apply(pr).CreateApproximationAttr("none")
                pc = PhysxSchema.PhysxCollisionAPI.Apply(pr)
                pc.CreateContactOffsetAttr(0.02)
                pc.CreateRestOffsetAttr(0.0)
                UsdShade.MaterialBindingAPI.Apply(pr).GetDirectBindingRel("physics").SetTargets(
                    [Sdf.Path("/World/PhysicsMaterials/ice")])
        st.GetRootLayer().Save()
        log(f"water.usda: {len(wb)} bodies ({'frozen' if frozen else 'open'}), "
            f"{self.counts['water']['water_area_m2']} m2")
        return path

    def write_terrain(self):
        st, path = self._new_layer("terrain.usdc")
        UsdGeom.Xform.Define(st, "/World")
        root = UsdGeom.Xform.Define(st, "/World/Terrain")
        Usd.ModelAPI(root.GetPrim()).SetKind(Kind.Tokens.component)
        mat = self._terrain_material(st, "/World/Terrain/Looks/TerrainMat", path)
        n = len(self.xs)
        nch = self.cfg["terrain"].get("chunks", 8)
        step = (n - 1) // nch
        cls_face_grid = self.surface_w.argmax(-1)  # per vertex dominant layer
        tris_total = 0
        for cj in range(nch):
            for ci in range(nch):
                i0, j0 = ci * step, cj * step
                i1, j1 = i0 + step, j0 + step
                xs = self.xs[i0:i1 + 1]
                ys = self.xs[j0:j1 + 1]
                Xc, Yc = np.meshgrid(xs, ys, indexing="xy")
                Hc = self.H[j0:j1 + 1, i0:i1 + 1]
                P = np.stack([Xc, Yc, Hc], -1).reshape(-1, 3).astype(np.float32)
                m = step + 1
                ii, jj = np.meshgrid(np.arange(step), np.arange(step), indexing="xy")
                v00 = (jj * m + ii).ravel()
                v10 = v00 + 1
                v01 = v00 + m
                v11 = v00 + m + 1
                # split along (i,j)-(i+1,j+1): lower tri (v00,v10,v11), upper (v00,v11,v01)
                F = np.empty((len(v00) * 2, 3), np.int32)
                F[0::2] = np.stack([v00, v10, v11], 1)
                F[1::2] = np.stack([v00, v11, v01], 1)
                gy, gx = np.gradient(self.H, self.tm.res)
                Nx = -gx[j0:j1 + 1, i0:i1 + 1].ravel()
                Ny = -gy[j0:j1 + 1, i0:i1 + 1].ravel()
                N = np.stack([Nx, Ny, np.ones_like(Nx)], 1)
                N /= np.linalg.norm(N, axis=1, keepdims=True)
                mesh = UsdGeom.Mesh.Define(st, f"/World/Terrain/Chunk_{ci}_{cj}")
                mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(P))
                mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(F), 3, np.int32)))
                mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(F.ravel()))
                mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(N.astype(np.float32)))
                mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
                mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
                mesh.CreateDoubleSidedAttr(False)
                pv = UsdGeom.PrimvarsAPI(mesh)
                pv.CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
                    Vt.Vec2fArray.FromNumpy(P[:, :2].astype(np.float32)))
                st1 = (P[:, :2] + self.half) / (2 * self.half)
                pv.CreatePrimvar("st1", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
                    Vt.Vec2fArray.FromNumpy(st1.astype(np.float32)))
                mesh.CreateExtentAttr([Gf.Vec3f(*P.min(0).tolist()), Gf.Vec3f(*P.max(0).tolist())])
                UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
                # collision: static triangle meshes, one per physics material (dominant surface at the face).
                # Per-face material GeomSubsets on one collider crash PhysX (Isaac Sim 6.2) as soon as an articulated
                # robot touches them, so each material gets its own invisible (purpose=guide) mesh instead.
                fc = cls_face_grid[j0:j1, i0:i1].ravel()
                face_cls = np.repeat(fc, 2)
                phys_of_layer = np.array([list(PHYS_MATERIALS).index(p) for p in self.surface_phys])
                fphys = phys_of_layer[face_cls]
                if self.water.bodies and not self.water.frozen:
                    wet_f = np.repeat(~np.isnan(self.water.level[j0:j1, i0:i1]).ravel(), 2)
                    fphys = np.where(wet_f, list(PHYS_MATERIALS).index("mud"), fphys)
                for pk in np.unique(fphys):
                    key = list(PHYS_MATERIALS)[pk]
                    Fk = F[fphys == pk]
                    used = np.unique(Fk)
                    remap = np.full(len(P), -1, np.int64)
                    remap[used] = np.arange(len(used))
                    cm = UsdGeom.Mesh.Define(st, f"/World/Terrain/Chunk_{ci}_{cj}/Collision_{key}")
                    cm.CreatePurposeAttr(UsdGeom.Tokens.guide)
                    cm.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(P[used]))
                    cm.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(Fk), 3, np.int32)))
                    cm.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(remap[Fk].ravel().astype(np.int32)))
                    cm.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
                    cm.CreateExtentAttr([Gf.Vec3f(*P[used].min(0).tolist()), Gf.Vec3f(*P[used].max(0).tolist())])
                    UsdPhysics.CollisionAPI.Apply(cm.GetPrim())
                    UsdPhysics.MeshCollisionAPI.Apply(cm.GetPrim()).CreateApproximationAttr("none")
                    pc = PhysxSchema.PhysxCollisionAPI.Apply(cm.GetPrim())
                    pc.CreateContactOffsetAttr(0.02)
                    pc.CreateRestOffsetAttr(0.0)
                    UsdShade.MaterialBindingAPI.Apply(cm.GetPrim()).GetDirectBindingRel("physics").SetTargets(
                        [Sdf.Path(f"/World/PhysicsMaterials/{key}")])
                tris_total += len(F)
        self.counts["terrain_triangles"] = tris_total
        self.counts["terrain_chunks"] = nch * nch
        st.GetRootLayer().Save()
        log(f"terrain.usdc: {nch*nch} chunks, {tris_total} tris")
        return path

    def _terrain_material(self, st, mpath, layer_file):
        mat = UsdShade.Material.Define(st, mpath)
        sh = UsdShade.Shader.Define(st, f"{mpath}/Shader")
        sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
        sh.SetSourceAsset(rel(f"{ROOT}/assets/materials/terrain_splat.mdl", layer_file), "mdl")
        sh.SetSourceAssetSubIdentifier("TerrainSplat4", "mdl")

        def tin(name, p, cs):
            a = sh.CreateInput(name, Sdf.ValueTypeNames.Asset)
            a.Set(Sdf.AssetPath(rel(p, layer_file)))
            a.GetAttr().SetColorSpace(cs)

        tin("splat_map", self.splat_path, "raw")
        for k, (s, t) in enumerate(zip(self.cfg["surfaces"], self.surface_tex)):
            tin(f"albedo_{k}", t["albedo"], "sRGB")
            tin(f"normal_{k}", t["normal"], "raw")
            tin(f"rough_{k}", t["rough"], "raw")
            sh.CreateInput(f"tile_{k}", Sdf.ValueTypeNames.Float).Set(float(s.get("tile", 4.0)))
            sh.CreateInput(f"tint_{k}", Sdf.ValueTypeNames.Float).Set(float(s.get("tint", 1.0)))
            sh.CreateInput(f"wet_{k}", Sdf.ValueTypeNames.Float).Set(float(s.get("wet", 1.0)))
        sh.CreateInput("wetness", Sdf.ValueTypeNames.Float).Set(float(self.cfg.get("wetness", 0.0)))
        out = sh.CreateOutput("out", Sdf.ValueTypeNames.Token)
        mat.CreateSurfaceOutput("mdl").ConnectToSource(out)
        mat.CreateDisplacementOutput("mdl").ConnectToSource(out)
        mat.CreateVolumeOutput("mdl").ConnectToSource(out)
        # UsdPreviewSurface fallback (baked albedo) for non-RTX consumers
        ps = UsdShade.Shader.Define(st, f"{mpath}/Preview")
        ps.CreateIdAttr("UsdPreviewSurface")
        rd = UsdShade.Shader.Define(st, f"{mpath}/st1Reader")
        rd.CreateIdAttr("UsdPrimvarReader_float2")
        rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st1")
        tx = UsdShade.Shader.Define(st, f"{mpath}/fallbackTex")
        tx.CreateIdAttr("UsdUVTexture")
        tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(rel(self.fallback_path, layer_file)))
        tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(rd.CreateOutput("result", Sdf.ValueTypeNames.Float2))
        ps.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
        ps.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
        mat.CreateSurfaceOutput().ConnectToSource(ps.CreateOutput("surface", Sdf.ValueTypeNames.Token))
        return mat

    def skirt_height(self, X, Y):
        """Height of the visual skirt (fine ring and far horizon ring) - one function so trees sit on it."""
        sk = self.cfg["terrain"].get("skirt", 40.0)
        far = max(self.cfg["terrain"].get("skirt_far", 0.0), 1.0)
        d = np.maximum(np.abs(X), np.abs(Y)) - self.half
        return self.tm.h0(X, Y) * (1 - 0.5 * smoothstep(sk, sk + far, d)) \
            + self.cfg["terrain"].get("skirt_rise", 3.0) * smoothstep(5, sk, d) \
            + self.cfg["terrain"].get("far_rise", 12.0) * smoothstep(sk, sk + far, d) ** 1.5

    def write_skirt(self):
        st, path = self._new_layer("skirt.usdc")
        UsdGeom.Xform.Define(st, "/World")
        sk = self.cfg["terrain"].get("skirt", 40.0)
        r = self.cfg["terrain"].get("skirt_res", 2.0)
        outer = self.half + sk
        xs = np.arange(-outer, outer + 1e-6, r)
        X, Y = np.meshgrid(xs, xs, indexing="xy")
        H = self.skirt_height(X, Y)
        inside = (np.abs(X) < self.half - r) & (np.abs(Y) < self.half - r)
        n = len(xs)
        P = np.stack([X, Y, H - 0.03], -1).reshape(-1, 3).astype(np.float32)
        ii, jj = np.meshgrid(np.arange(n - 1), np.arange(n - 1), indexing="xy")
        keepq = ~(inside[:-1, :-1] & inside[1:, 1:] & inside[:-1, 1:] & inside[1:, :-1])
        v00 = (jj * n + ii)[keepq]
        F = np.concatenate([np.stack([v00, v00 + 1, v00 + n + 1], 1), np.stack([v00, v00 + n + 1, v00 + n], 1)])
        mesh = UsdGeom.Mesh.Define(st, "/World/Skirt/Ground")
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(P))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(F), 3, np.int32)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(F.astype(np.int32).ravel()))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        pv = UsdGeom.PrimvarsAPI(mesh)
        pv.CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
            Vt.Vec2fArray.FromNumpy(P[:, :2].astype(np.float32)))
        st1 = (P[:, :2] + self.half) / (2 * self.half)
        st1 = 1 - np.abs(1 - np.mod(st1, 2))
        pv.CreatePrimvar("st1", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
            Vt.Vec2fArray.FromNumpy(st1.astype(np.float32)))
        mesh.CreateExtentAttr([Gf.Vec3f(*P.min(0).tolist()), Gf.Vec3f(*P.max(0).tolist())])
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).GetDirectBindingRel().SetTargets(
            [Sdf.Path("/World/Terrain/Looks/TerrainMat")])
        far = self.cfg["terrain"].get("skirt_far", 0.0)
        if far > 0:  # coarse horizon ring, overlaps the fine skirt by one cell, sits 0.3 m lower
            rf = 10.0
            fo = outer + far
            xs2 = np.arange(-fo, fo + 1e-6, rf)
            X2, Y2 = np.meshgrid(xs2, xs2, indexing="xy")
            H2 = self.skirt_height(X2, Y2) - 0.3
            n2 = len(xs2)
            ins2 = (np.abs(X2) < outer - rf) & (np.abs(Y2) < outer - rf)
            P2 = np.stack([X2, Y2, H2], -1).reshape(-1, 3).astype(np.float32)
            ii2, jj2 = np.meshgrid(np.arange(n2 - 1), np.arange(n2 - 1), indexing="xy")
            kq = ~(ins2[:-1, :-1] & ins2[1:, 1:] & ins2[:-1, 1:] & ins2[1:, :-1])
            w00 = (jj2 * n2 + ii2)[kq]
            F2 = np.concatenate([np.stack([w00, w00 + 1, w00 + n2 + 1], 1), np.stack([w00, w00 + n2 + 1, w00 + n2], 1)])
            m2 = UsdGeom.Mesh.Define(st, "/World/Skirt/Horizon")
            m2.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(P2))
            m2.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(F2), 3, np.int32)))
            m2.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(F2.astype(np.int32).ravel()))
            m2.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            pv2 = UsdGeom.PrimvarsAPI(m2)
            pv2.CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
                Vt.Vec2fArray.FromNumpy(P2[:, :2].astype(np.float32)))
            # splat: mirror-fold far coordinates back into the map so layer patches continue naturally
            f = (P2[:, :2] + self.half) / (2 * self.half)
            f = 1 - np.abs(1 - np.mod(f, 2))
            pv2.CreatePrimvar("st1", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
                Vt.Vec2fArray.FromNumpy(f.astype(np.float32)))
            m2.CreateExtentAttr([Gf.Vec3f(*P2.min(0).tolist()), Gf.Vec3f(*P2.max(0).tolist())])
            UsdShade.MaterialBindingAPI.Apply(m2.GetPrim()).GetDirectBindingRel().SetTargets(
                [Sdf.Path("/World/Terrain/Looks/TerrainMat")])
        # decorative far trees (visual only, collision deactivated)
        sk_cfg = self.cfg.get("skirt_trees")
        ntrees = 0
        if sk_cfg:
            names = list(sk_cfg["species"])
            ext = sk_cfg.get("extent", sk)
            cand = self.rng.uniform(-(self.half + ext), self.half + ext, (sk_cfg["count"] * 8, 2))
            dd = np.maximum(np.abs(cand[:, 0]), np.abs(cand[:, 1])) - self.half
            cand = cand[(dd > 4) & (dd < ext - 2)]
            dens = smoothstep(-0.2, 0.4, self.nf.fbm("skirttrees", cand[:, 0], cand[:, 1], 30.0, octaves=3))
            cand = cand[self.rng.random(len(cand)) < dens][: sk_cfg["count"]]
            for k, (x, y) in enumerate(cand):
                nm = names[self.rng.integers(len(names))]
                lo, hi = self._reg_scale(nm)
                s = float(self.rng.uniform(lo, hi))
                dd_ = max(abs(x), abs(y)) - self.half
                hz = float(self.skirt_height(np.array([x]), np.array([y]))[0]) - (0.15 if dd_ < sk else 0.6)
                p = st.DefinePrim(f"/World/Skirt/Trees/T_{k:04d}", "Xform")
                p.GetReferences().AddReference(rel(f"{ROOT}/{LIB[nm]['file']}", path))
                xf = UsdGeom.Xformable(p)
                xf.AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), hz))
                xf.AddOrientOp().Set(mat_to_quatf(rot_z(self.rng.uniform(0, 2 * np.pi))))
                xf.AddScaleOp().Set(Gf.Vec3f(s, s, s))
                st.OverridePrim(p.GetPath().AppendChild("Collision")).SetActive(False)
                ntrees += 1
        self.counts["skirt_trees"] = ntrees
        st.GetRootLayer().Save()
        return path

    def _write_instance(self, st, ppath, rec, layer_file):
        p = st.DefinePrim(ppath, "Xform")
        p.GetReferences().AddReference(rel(f"{ROOT}/{LIB[rec['name']]['file']}", layer_file))
        xf = UsdGeom.Xformable(p)
        xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in rec["t"]]))
        xf.AddOrientOp().Set(mat_to_quatf(rec["R"]))
        xf.AddScaleOp().Set(Gf.Vec3f(rec["s"], rec["s"], rec["s"]))
        return p

    def write_obstacles(self):
        st, path = self._new_layer("obstacles.usdc")
        UsdGeom.Xform.Define(st, "/World")
        UsdGeom.Scope.Define(st, "/World/Obstacles")
        groups = {"tree": "Trees", "shrub_solid": "Shrubs", "shrub_woody": "WoodyShrubs", "shrub_soft": "SoftVegetation",
                  "rock": "Rocks", "log": "Logs"}
        cnt = {}
        for rec in self.instances:
            g = groups[rec["cls"]]
            k = cnt.get(g, 0)
            cnt[g] = k + 1
            p = self._write_instance(st, f"/World/Obstacles/{g}/{g[:-1] if g.endswith('s') else g}_{k:05d}", rec, path)
            if rec["cls"] != "shrub_soft":
                UsdShade.MaterialBindingAPI.Apply(p).GetDirectBindingRel("physics").SetTargets(
                    [Sdf.Path(f"/World/PhysicsMaterials/{LIB[rec['name']]['phys']}")])
        self.counts["obstacles"] = cnt
        self.counts["obstacle_prototypes"] = sorted({r["name"] for r in self.instances})
        st.GetRootLayer().Save()
        log("obstacles:", cnt)
        return path

    def write_debris(self):
        st, path = self._new_layer("debris_dynamic.usda")
        UsdGeom.Xform.Define(st, "/World")
        UsdGeom.Scope.Define(st, "/World/Debris")
        grp = {"debris": "Small", "log": "Logs", "rock": "Rocks"}
        cnt = {}
        for rec in self.debris:
            g = grp.get(rec["cls"], "Small")
            k = cnt.get(g, 0)
            cnt[g] = k + 1
            p = self._write_instance(st, f"/World/Debris/{g}/D_{k:04d}", rec, path)
            UsdPhysics.RigidBodyAPI.Apply(p)
            mass = UsdPhysics.MassAPI.Apply(p)
            # dry wood ~600 kg/m3, rock ~2600 kg/m3; hull volume over-estimates -> fill factor below
            dens = 600.0 if LIB[rec["name"]]["phys"] == "wood" else 2600.0
            vol = LIB[rec["name"]].get("volume", 0.001) * rec["s"] ** 3
            fill = {"log": 0.7, "rock": 0.75}.get(rec["cls"], 0.35 if dens < 1000 else 0.6)  # branches: hull >> wood
            mass.CreateMassAttr(float(max(vol * dens * fill, 0.05)))
            rb = PhysxSchema.PhysxRigidBodyAPI.Apply(p)
            rb.CreateSleepThresholdAttr(0.005)
            rb.CreateStabilizationThresholdAttr(0.001)
            rb.CreateMaxDepenetrationVelocityAttr(1.0)
            rb.CreateLinearDampingAttr(0.05)
            rb.CreateAngularDampingAttr(0.2)
            UsdShade.MaterialBindingAPI.Apply(p).GetDirectBindingRel("physics").SetTargets(
                [Sdf.Path(f"/World/PhysicsMaterials/{LIB[rec['name']]['phys']}")])
        self.counts["dynamic_bodies"] = cnt
        st.GetRootLayer().Save()
        return path

    def write_groundcover(self):
        st, path = self._new_layer("groundcover.usdc")
        UsdGeom.Xform.Define(st, "/World")
        UsdGeom.Scope.Define(st, "/World/GroundCover")
        csz = self.cfg.get("groundcover_chunk", 25.0)
        recs = self.groundcover
        if not recs:
            st.GetRootLayer().Save()
            return path
        T = np.array([r["t"] for r in recs])
        ci = np.floor((T[:, 0] + self.half) / csz).astype(int)
        cj = np.floor((T[:, 1] + self.half) / csz).astype(int)
        names = sorted({r["name"] for r in recs})
        for key in sorted(set(zip(ci, cj))):
            sel = np.nonzero((ci == key[0]) & (cj == key[1]))[0]
            pi_path = f"/World/GroundCover/Chunk_{key[0]}_{key[1]}"
            pi = UsdGeom.PointInstancer.Define(st, pi_path)
            used = sorted({recs[i]["name"] for i in sel})
            protos = []
            for nm in used:
                pp = st.DefinePrim(f"{pi_path}/Prototypes/{nm}", "Xform")
                pp.GetReferences().AddReference(rel(f"{ROOT}/{LIB[nm]['file']}", path))
                protos.append(pp.GetPath())
            pi.CreatePrototypesRel().SetTargets(protos)
            pi.CreateProtoIndicesAttr(Vt.IntArray([used.index(recs[i]["name"]) for i in sel]))
            pi.CreatePositionsAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, recs[i]["t"])) for i in sel]))
            pi.CreateOrientationsAttr(Vt.QuathArray([mat_to_quath(recs[i]["R"]) for i in sel]))
            pi.CreateScalesAttr(Vt.Vec3fArray([Gf.Vec3f(recs[i]["s"], recs[i]["s"], recs[i]["s"]) for i in sel]))
        cnt = {}
        for r in recs:
            cnt[r["name"]] = cnt.get(r["name"], 0) + 1
        self.counts["groundcover_instances"] = len(recs)
        self.counts["groundcover_by_asset"] = cnt
        st.GetRootLayer().Save()
        log(f"groundcover: {len(recs)} instances in {len(set(zip(ci, cj)))} PointInstancers")
        return path

    def write_lighting(self):
        st, path = self._new_layer("lighting.usda")
        UsdGeom.Xform.Define(st, "/World")
        lc = self.cfg["lighting"]
        UsdGeom.Scope.Define(st, "/World/Environment")
        sun = UsdLux.DistantLight.Define(st, "/World/Environment/Sun")
        sun.CreateIntensityAttr(lc["sun_intensity"])
        sun.CreateAngleAttr(lc.get("sun_angle", 0.53))
        sun.CreateEnableColorTemperatureAttr(True)
        sun.CreateColorTemperatureAttr(lc.get("sun_kelvin", 5500))
        el, az = np.radians(lc["sun_elevation"]), np.radians(lc["sun_azimuth"])
        d = -np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])  # light travel dir
        R = align_z_to(-d)  # DistantLight emits along its -Z
        UsdGeom.Xformable(sun).AddOrientOp().Set(mat_to_quatf(R))
        dome = UsdLux.DomeLight.Define(st, "/World/Environment/Sky")
        dome.CreateIntensityAttr(lc["dome_intensity"])
        dome.CreateTextureFileAttr(Sdf.AssetPath(rel(f"{ASSETS}/External_CC0/hdri/{lc['hdri']}_4k.hdr", path)))
        dome.CreateTextureFormatAttr(UsdLux.Tokens.latlong)
        if "dome_tint" in lc:
            dome.CreateColorAttr(Gf.Vec3f(*lc["dome_tint"]))
        UsdGeom.Xformable(dome).AddRotateZOp().Set(float(lc.get("dome_rotate_z", 0.0)))
        cs = lc.get("cloud_shadows")
        if cs:
            self._cloud_rig(st, path, cs, lc)
        st.GetRootLayer().Save()
        return path

    def _cloud_rig(self, st, layer_file, cs, lc):
        """Large shadow-only plane with a tiling cloud cutout, animated with time samples (loops)."""
        UsdGeom.Xform.Define(st, "/World/Environment/CloudShadows")
        res = 1024
        u = np.linspace(0, 1, res, endpoint=False)
        U, V = np.meshgrid(u, u, indexing="xy")
        # tileable noise via sampling on a torus
        nf = NoiseField(self.seed + 77)
        ang1, ang2 = U * 2 * np.pi, V * 2 * np.pi
        R1, R2 = 3.0, 3.0
        xx = R1 * np.cos(ang1) + 50
        yy = R1 * np.sin(ang1) + R2 * np.cos(ang2)
        zz = R2 * np.sin(ang2)
        v = nf.fbm("cloudA", xx + 0.7 * zz, yy - 0.3 * zz, 2.2, octaves=5) + 0.35 * nf.fbm("cloudB", yy, zz + xx, 1.1, 4)
        cov = cs.get("coverage", 0.45)
        thr = np.quantile(v, 1 - cov)
        alpha = smoothstep(thr - 0.08, thr + 0.12, v) * cs.get("opacity", 0.85)
        mpath = f"{self.out}/textures/cloud_mask.png"
        Image.fromarray((alpha * 255).astype(np.uint8), "L").save(mpath)
        size = cs.get("tile_size", 400.0)
        z = cs.get("height", 250.0)
        ext = size * 1.5
        mesh = UsdGeom.Mesh.Define(st, "/World/Environment/CloudShadows/Plane")
        mesh.CreatePointsAttr([(-ext, -ext, 0), (ext, -ext, 0), (ext, ext, 0), (-ext, ext, 0)])
        mesh.CreateFaceVertexCountsAttr([4])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        mesh.CreateNormalsAttr([(0, 0, 1)] * 4)
        mesh.CreateDoubleSidedAttr(True)
        rep = ext * 2 / size
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
            [(0, 0), (rep, 0), (rep, rep), (0, rep)])
        mesh.CreateExtentAttr([Gf.Vec3f(-ext, -ext, 0), Gf.Vec3f(ext, ext, 0)])
        pv = UsdGeom.PrimvarsAPI(mesh)
        pv.CreatePrimvar("hideForCamera", Sdf.ValueTypeNames.Bool).Set(True)  # invisible to primary rays
        pv.CreatePrimvar("isLight", Sdf.ValueTypeNames.Bool).Set(False)
        mat = UsdShade.Material.Define(st, "/World/Environment/CloudShadows/CloudMat")
        sh = UsdShade.Shader.Define(st, "/World/Environment/CloudShadows/CloudMat/Shader")
        sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
        sh.SetSourceAsset("OmniPBR.mdl", "mdl")
        sh.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
        sh.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.8, 0.8, 0.8))
        sh.CreateInput("enable_opacity", Sdf.ValueTypeNames.Bool).Set(True)
        sh.CreateInput("enable_opacity_texture", Sdf.ValueTypeNames.Bool).Set(True)
        oi = sh.CreateInput("opacity_texture", Sdf.ValueTypeNames.Asset)
        oi.Set(Sdf.AssetPath(rel(mpath, layer_file)))
        oi.GetAttr().SetColorSpace("raw")
        sh.CreateInput("opacity_mode", Sdf.ValueTypeNames.Int).Set(1)
        sh.CreateInput("opacity_threshold", Sdf.ValueTypeNames.Float).Set(0.0)
        o = sh.CreateOutput("out", Sdf.ValueTypeNames.Token)
        mat.CreateSurfaceOutput("mdl").ConnectToSource(o)
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
        # animation: wind-driven drift; loops seamlessly every `period` seconds (one tile of travel)
        fps = 24.0
        period = size / cs.get("wind_speed", 8.0)
        nfr = int(period * fps)
        st.SetStartTimeCode(0)
        st.SetEndTimeCode(nfr)
        st.SetTimeCodesPerSecond(fps)
        st.SetFramesPerSecond(fps)
        wd = np.radians(cs.get("wind_dir_deg", 30.0))
        xf = UsdGeom.Xformable(UsdGeom.Xform.Get(st, "/World/Environment/CloudShadows"))
        op = xf.AddTranslateOp()
        for f in (0, nfr):
            dd = size * f / nfr
            op.Set(Gf.Vec3d(dd * np.cos(wd), dd * np.sin(wd), z), Usd.TimeCode(f))
        # variable sun intensity: gusty brightness fluctuation (+-15 %), looping
        sun = UsdLux.DistantLight.Get(st, "/World/Environment/Sun")
        base = lc["sun_intensity"]
        ia = sun.GetIntensityAttr()
        for f in range(0, nfr + 1, max(1, nfr // 24)):
            ph = 2 * np.pi * f / nfr
            ia.Set(float(base * (1 + 0.1 * np.sin(3 * ph) + 0.05 * np.sin(7 * ph + 1.3))), Usd.TimeCode(f))
        self.counts["cloud_loop_seconds"] = round(period, 1)

    def write_root(self, layers):
        path = f"{self.out}/{self.name}.usda"
        if os.path.exists(path):
            os.remove(path)
        lay = Sdf.Layer.CreateNew(path)
        # strongest first: lighting/physics overrides above geometry
        for l_ in layers:
            lay.subLayerPaths.append("./" + os.path.basename(l_))
        st = Usd.Stage.Open(lay)
        UsdGeom.SetStageMetersPerUnit(st, 1.0)
        UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
        UsdPhysics.SetStageKilogramsPerUnit(st, 1.0)
        w = UsdGeom.Xform.Define(st, "/World")
        st.SetDefaultPrim(w.GetPrim())
        Usd.ModelAPI(w.GetPrim()).SetKind(Kind.Tokens.assembly)
        nav = UsdGeom.Xform.Define(st, "/World/Nav")
        sx, sy = self.cfg["spawn"]["xy"]
        sz = float(self.tm.height_at(sx, sy))
        sp = UsdGeom.Xform.Define(st, "/World/Nav/Spawn")
        sp.AddTranslateOp().Set(Gf.Vec3d(sx, sy, sz))
        sp.AddRotateZOp().Set(float(self.cfg["spawn"].get("yaw_deg", 0.0)))
        sp.GetPrim().SetCustomDataByKey("offroad:spawn_area_m", float(self.cfg["spawn"]["size"]))
        for k, g in enumerate(self.cfg["goals"]):
            gp = UsdGeom.Xform.Define(st, f"/World/Nav/Goal_{k}")
            gp.AddTranslateOp().Set(Gf.Vec3d(g[0], g[1], float(self.tm.height_at(g[0], g[1]))))
        egg = getattr(self, "eggs", None)
        if egg is not None and egg.enabled and not self.cfg["lighting"].get("cloud_shadows"):
            el = Sdf.Layer.FindOrOpen(f"{self.out}/easter_eggs.usdc")
            st.SetStartTimeCode(el.startTimeCode)
            st.SetEndTimeCode(el.endTimeCode)
            st.SetTimeCodesPerSecond(el.timeCodesPerSecond)
            st.SetFramesPerSecond(el.framesPerSecond)
        if self.cfg["lighting"].get("cloud_shadows"):
            lt = Sdf.Layer.FindOrOpen(f"{self.out}/lighting.usda")
            st.SetStartTimeCode(lt.startTimeCode)
            st.SetEndTimeCode(lt.endTimeCode)
            st.SetTimeCodesPerSecond(lt.timeCodesPerSecond)
            st.SetFramesPerSecond(lt.framesPerSecond)
        # render settings: Kit applies root-layer customLayerData["renderSettings"] on stage open
        rs = {}
        for k, v in self.cfg.get("render_settings", {}).items():
            key = k.lstrip("/").replace("/", ":")
            rs[key] = Gf.Vec3f(*v) if isinstance(v, list) else v
        cld = lay.customLayerData
        cld["renderSettings"] = rs
        cld["offroad"] = {"name": self.name, "title": self.cfg.get("title", ""), "seed": int(self.seed),
                          "size_m": float(2 * self.half), "generator": "offroad/tools/generate_world.py"}
        lay.customLayerData = cld
        lay.documentation = self.cfg.get("title", self.name)
        st.Save()
        return path

    # --------------------------------------------------------------------------------------------
    def write_nav(self):
        meta = dict(name=self.name, title=self.cfg.get("title"), seed=int(self.seed), size_m=2 * self.half,
                    spawn=dict(xy=self.cfg["spawn"]["xy"], z=float(self.tm.height_at(*self.cfg["spawn"]["xy"])),
                               size_m=self.cfg["spawn"]["size"], yaw_deg=self.cfg["spawn"].get("yaw_deg", 0.0)),
                    goals=[dict(xy=g, z=float(self.tm.height_at(g[0], g[1]))) for g in self.cfg["goals"]],
                    route_check=self.route_check, counts=self.counts, water=self.water.summary(), negative_obstacles=self.neg.summary(),
                    easter_eggs=getattr(self, 'eggs', None) and self.eggs.placed or [],
                    tour_path=[[round(float(a), 2), round(float(b), 2)] for a, b in getattr(self, "tour_path", [])],
                    tour_stops=getattr(self, "tour_stops", []),
                    terrain=dict(h_min=float(self.H.min()), h_max=float(self.H.max()),
                                 slope_p50=float(np.percentile(self.slope, 50)),
                                 slope_p95=float(np.percentile(self.slope, 95)),
                                 slope_max=float(self.slope.max()), res_m=self.tm.res))
        json.dump(meta, open(f"{self.out}/nav/metadata.json", "w"), indent=1)
        # canopy top (1 m grid, metres): highest vegetation over each cell, so tour cameras can stay out of crowns
        nc = int(2 * self.half) + 1
        top = np.full((nc, nc), -1e3, np.float32)
        xc = np.linspace(-self.half, self.half, nc)
        for r in self.instances:
            if r["cls"] not in ("tree",) and not r["cls"].startswith("shrub"):
                continue
            ht = LIB.get(r["name"], {}).get("height", 1.0) * r["s"]
            if ht < 1.2:
                continue
            x, y, z0 = r["t"]
            rad = max(0.55 * r.get("fr", 1.0), 0.8)
            i0, i1 = max(int(x - rad + self.half), 0), min(int(x + rad + self.half) + 2, nc)
            j0, j1 = max(int(y - rad + self.half), 0), min(int(y + rad + self.half) + 2, nc)
            if i1 <= i0 or j1 <= j0:
                continue
            m_ = (xc[None, i0:i1] - x) ** 2 + (xc[j0:j1, None] - y) ** 2 < rad * rad
            top[j0:j1, i0:i1] = np.where(m_, np.maximum(top[j0:j1, i0:i1], z0 + ht), top[j0:j1, i0:i1])
        np.save(f"{self.out}/nav/canopy_top.npy", top)
        # ground-truth heightmap (float32, metres) row j = y, col i = x, origin at (-half,-half), res_m spacing
        np.save(f"{self.out}/nav/heightmap.npy", self.water.surface_height().astype(np.float32))
        # top-down preview: hillshade + occupancy + routes
        gy, gx = np.gradient(self.H, self.tm.res)
        sl = np.arctan(np.hypot(gx, gy))
        asp = np.arctan2(-gx, gy)
        hs = np.clip(np.sin(0.7) * np.cos(sl) + np.cos(0.7) * np.sin(sl) * np.cos(np.radians(315) - asp), 0, 1)
        k = 2
        img = np.stack([hs[::k, ::k]] * 3, -1) * 0.7 + 0.3 * self.surface_w[::k, ::k, :3]
        wm = ~np.isnan(self.water.level[::k, ::k])
        img[wm] = img[wm] * 0.3 + (np.array([0.75, 0.9, 1.0]) if self.water.frozen else np.array([0.1, 0.3, 0.8])) * 0.7
        n2 = img.shape[0]
        occ = ndimage.zoom(self.occ.astype(float), n2 / self.occ.shape[0], order=0)[:n2, :n2] > 0.5
        img[occ] = img[occ] * 0.3 + np.array([0.6, 0.1, 0.1]) * 0.7
        stp = ndimage.zoom(self.steep.astype(float), n2 / self.steep.shape[0], order=0)[:n2, :n2] > 0.5
        img[stp] = img[stp] * 0.5 + np.array([0.9, 0.6, 0.0]) * 0.5
        res2 = self.tm.res * k
        for r in self.route_check:
            for (x, y) in r["path"]:
                i, j = int((x + self.half) / res2), int((y + self.half) / res2)
                img[max(j - 1, 0):j + 2, max(i - 1, 0):i + 2] = [0.1, 0.4, 1.0]
        sx, sy = self.cfg["spawn"]["xy"]
        s2 = int(self.cfg["spawn"]["size"] / 2 / res2)
        ci, cj = int((sx + self.half) / res2), int((sy + self.half) / res2)
        img[cj - s2:cj + s2, ci - s2:ci + s2] = img[cj - s2:cj + s2, ci - s2:ci + s2] * 0.4 + np.array([0, 1, 0]) * 0.6
        for g in self.cfg["goals"]:
            gi, gj = int((g[0] + self.half) / res2), int((g[1] + self.half) / res2)
            img[gj - 5:gj + 6, gi - 5:gi + 6] = [1, 1, 0]
        Image.fromarray((np.clip(img, 0, 1)[::-1] * 255).astype(np.uint8)).save(f"{self.out}/nav/topdown.png")
        # occupancy map (ROS map_server convention: 0 free / 100 occupied; PGM white=free)
        occmap = np.where(self.occ | self.steep, 0, 254).astype(np.uint8)[::-1]
        Image.fromarray(occmap).save(f"{self.out}/nav/occupancy.png")
        with open(f"{self.out}/nav/occupancy.yaml", "w") as f:
            f.write(f"image: occupancy.png\nresolution: {self.cell1}\norigin: [{-self.half}, {-self.half}, 0.0]\n"
                    f"negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
                    f"# obstacles inflated by robot radius 0.4 m; slopes > {self.cfg.get('routes', {}).get('verify_max_slope', 30)} deg marked occupied\n")

    # --------------------------------------------------------------------------------------------
    def run(self):
        t0 = time.time()
        self.build_terrain()
        self.water = Water(self)
        self.water.carve_ponds()
        self.plan_routes()
        self.water.carve_puddles()
        self.neg = NegativeObstacles(self)
        self.neg.carve()
        if self.neg.items:
            log(f"negative obstacles: {[(o['kind'], o['size_m'], o['depth_m']) for o in self.neg.items]}")
        self.eggs = EasterEggs(self) if EasterEggs is not None else _NoEggs()
        self.eggs.terrain_mods()
        self.build_surfaces()
        self.scatter_all()
        self.eggs.place()
        self.plan_tour()
        self.verify_routes()
        layers = [self.write_lighting(), self.write_physics(), self.write_debris(), self.write_obstacles(),
                  self.write_groundcover(), self.write_water(), self.write_terrain(), self.write_skirt()]
        egg_layer = self.eggs.write(self.out)
        if egg_layer:
            layers.insert(-2, egg_layer)
            log(f"easter eggs: {[e['kind'] for e in self.eggs.placed]}")
        root = self.write_root(layers)
        self.write_nav()
        log(f"DONE {root} in {time.time()-t0:.1f}s")
        return root


class _NoEggs:
    """Stand-in when the optional easter_eggs module is not installed."""
    enabled = False
    placed, blocks, plans = [], [], []

    def terrain_mods(self):
        pass

    def place(self):
        pass

    def write(self, out_dir):
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("config")
    ap.add_argument("--seed", type=int, default=None)
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    # optional private overlay (git-ignored): configs/private/<same name>.yaml is deep-merged over the config
    priv = os.path.join(os.path.dirname(os.path.abspath(a.config)), "private", os.path.basename(a.config))
    if os.path.exists(priv):
        def merge(d, o):
            for k, v in o.items():
                d[k] = merge(d.get(k) or {}, v) if isinstance(v, dict) and isinstance(d.get(k), dict) else v
            return d
        cfg = merge(cfg, yaml.safe_load(open(priv)) or {})
        log(f"merged private overlay {priv}")
    World(cfg, a.seed).run()


if __name__ == "__main__":
    main()
