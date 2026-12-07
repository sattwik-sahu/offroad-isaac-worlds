"""Natural standing water: ponds and puddles carved into the heightmap, plus their USD surfaces.

Site choice follows simple hydrology: water collects where flow accumulates (wetness), the ground is flat and the
cell lies below its neighbourhood (closed depression). Ponds avoid the spawn pad, goals and each other; puddles
prefer the planned routes (where real tracks hold puddles) but never sit on the spawn pad or goals.

Outline: a smooth closed loop, r(theta) = R (1 + sum_k a_k cos(k theta + phi_k)) for k = 2..5 plus a faint noise
wobble. Inside it the ground is replaced by a designed profile (smooth bowl below the water `level`, a low bank just
outside, blended back into the terrain), so the waterline is a clean loop. The water / ice surface is a polar mesh
(fan of rings) whose rim follows the same outline slightly outside the waterline and tucks under the bank.

Config (per world):
  water:
    ponds: 3                 pond_radius: [5, 9]      pond_depth: [0.6, 1.2]
    puddles: 14              puddle_radius: [1, 2.5]  puddle_depth: [0.08, 0.25]
    frozen: false            shore_layer: 1           # surface layer painted on the banks / bed
    color: [0.45, 0.42, 0.33]                         # absorption tint (murky)
"""
import math
import os

import numpy as np
from PIL import Image
from scipy import ndimage


def smoothstep(a, b, x):
    t = np.clip((x - a) / (b - a + 1e-12), 0, 1)
    return t * t * (3 - 2 * t)


class Water:
    def __init__(self, world):
        self.w = world
        self.cfg = world.cfg.get("water") or {}
        self.bodies = []
        H = world.H
        self.level = np.full(H.shape, np.nan)   # water/ice surface height where flooded
        self.depth = np.zeros(H.shape)          # water depth (m)

    @property
    def frozen(self):
        return bool(self.cfg.get("frozen", False))

    # ------------------------------------------------------------------ site selection
    def _score(self, prefer_routes=False):
        w = self.w
        res = w.tm.res
        Hs = ndimage.gaussian_filter(w.H, 6.0 / res)
        sl = ndimage.gaussian_filter(w.slope, 2.0 / res)
        depr = np.clip((Hs - w.H) / 0.5, -1, 1)                   # below neighbourhood -> collects water
        s = 1.2 * ndimage.gaussian_filter(w.wet, 1.0 / res) + 0.6 * depr
        s *= 1 - smoothstep(3.0, 7.0, sl)
        s += 0.15 * w.nf.fbm("watersite", w.X, w.Y, 20.0, octaves=2)
        if prefer_routes and hasattr(w, "route_dist"):
            s += 0.8 * (1 - smoothstep(1.0, 4.0, w.route_dist))
        return s

    def _pick(self, n, rad, prefer_routes, kind):
        w = self.w
        if n <= 0:
            return []
        s = self._score(prefer_routes)
        X, Y = w.X, w.Y
        sx, sy = w.cfg["spawn"]["xy"]
        ss = w.cfg["spawn"]["size"] / 2
        out = []
        rng = np.random.default_rng(w.seed + (77 if kind == "pond" else 78))
        stride = 4  # candidates on a 1 m lattice
        cand = np.argwhere(np.ones_like(s[::stride, ::stride], bool)) * stride
        order = np.argsort(-s[cand[:, 0], cand[:, 1]])
        for k in order:
            if len(out) >= n:
                break
            j, i = cand[k]
            x, y = float(X[j, i]), float(Y[j, i])
            R = float(rng.uniform(*rad))
            if abs(x) > w.half - R - 5 or abs(y) > w.half - R - 5:
                continue
            if max(abs(x - sx), abs(y - sy)) < ss + R + (6 if kind == "pond" else 2):
                continue
            if any(math.hypot(x - g[0], y - g[1]) < R + (8 if kind == "pond" else 3) for g in w.cfg["goals"]):
                continue
            if any(math.hypot(x - b["xy"][0], y - b["xy"][1]) < R + b["radius"] + (10 if kind == "pond" else 4)
                   for b in self.bodies + out):
                continue
            out.append(dict(kind=kind, xy=[x, y], radius=R))
        return out

    # ------------------------------------------------------------------ shape
    def _shape(self, b, key):
        """Smooth closed outline: a radial Fourier series r(theta) = R (1 + sum a_k cos(k theta + phi_k)), k = 2..5
        (an elongated, lobed, loopy loop), plus a faint low-frequency noise wobble. Stored on the body."""
        import zlib
        rng = np.random.default_rng(self.w.seed * 7919 + zlib.crc32(key.encode()))
        amp = 0.26 if b["kind"] == "pond" else 0.2
        harm = [(k, float(amp * rng.uniform(0.45, 1.0) / k ** 0.8), float(rng.uniform(0, 2 * np.pi))) for k in (2, 3, 4, 5)]
        b["shape"] = dict(harm=harm, key=key, wob=0.05, wob_scale=max(b["radius"] * 0.8, 1.5))
        return b

    def dn(self, b, X, Y):
        """Normalised distance to the body outline (1.0 on the outline)."""
        x, y, R = b["xy"][0], b["xy"][1], b["radius"]
        sh = b["shape"]
        th = np.arctan2(Y - y, X - x)
        rf = 1.0 + sum(a * np.cos(k * th + ph) for k, a, ph in sh["harm"])
        wob = sh["wob"] * self.w.nf.fbm(sh["key"], X, Y, sh["wob_scale"], octaves=2)
        return np.hypot(X - x, Y - y) / (R * rf) + wob

    def outline(self, b, dn_edge=1.06, n_theta=144):
        """Radius of the dn == dn_edge contour along n_theta rays (for the smooth polar water mesh)."""
        x, y, R = b["xy"][0], b["xy"][1], b["radius"]
        th = np.linspace(0, 2 * np.pi, n_theta, endpoint=False)
        r = np.linspace(0, 1.8 * R, 361)
        XX = x + np.cos(th)[:, None] * r[None]
        YY = y + np.sin(th)[:, None] * r[None]
        d = self.dn(b, XX, YY)
        out = np.empty(n_theta)
        for i in range(n_theta):
            k = int(np.argmax(d[i] >= dn_edge)) if (d[i] >= dn_edge).any() else len(r) - 1
            k = max(k, 1)
            f = (dn_edge - d[i, k - 1]) / max(d[i, k] - d[i, k - 1], 1e-9)
            out[i] = r[k - 1] + np.clip(f, 0, 1) * (r[k] - r[k - 1])
        return th, out

    # ------------------------------------------------------------------ carving
    def _carve(self, b, depth, key):
        """Replace the ground inside the outline by a designed profile: smooth bowl below `level`, a low bank just
        outside (so the waterline is a clean, smooth loop rather than following flat noisy ground), blended back
        into the original terrain over ~0.4 R."""
        w = self.w
        res = w.tm.res
        self._shape(b, key)
        x, y, R = b["xy"][0], b["xy"][1], b["radius"]
        pad = R * 2.0 + 2
        i0 = max(int((x - pad + w.half) / res), 0)
        i1 = min(int((x + pad + w.half) / res) + 1, len(w.xs))
        j0 = max(int((y - pad + w.half) / res), 0)
        j1 = min(int((y + pad + w.half) / res) + 1, len(w.xs))
        Xw, Yw = w.X[j0:j1, i0:i1], w.Y[j0:j1, i0:i1]
        Hw = w.H[j0:j1, i0:i1]
        dn = self.dn(b, Xw, Yw)
        ring = (dn > 0.92) & (dn < 1.12)
        level = float(np.percentile(Hw[ring], 15)) - 0.01
        bank = 0.16 if b["kind"] == "pond" else 0.06
        bowl = depth * np.clip(1 - (dn / 0.88) ** 2, 0, 1) ** 0.7
        P = level - bowl + bank * smoothstep(0.80, 1.10, dn)
        wgt = 1 - smoothstep(1.06, 1.5, dn)
        Hn = Hw * (1 - wgt) + P * wgt
        w.H[j0:j1, i0:i1] = Hn
        flooded = (dn < 1.0) & (Hn < level)
        lv = self.level[j0:j1, i0:i1]
        lv[flooded] = level
        dp = self.depth[j0:j1, i0:i1]
        dp[flooded] = np.maximum(dp[flooded], level - Hn[flooded])
        b.update(level=round(level, 3), level_exact=level, max_depth=round(float((level - Hn[flooded]).max()) if flooded.any() else 0, 2),
                 area_m2=round(float(flooded.sum() * res * res), 1), window=(j0, j1, i0, i1))
        return b

    def carve_ponds(self):
        c = self.cfg
        rng = np.random.default_rng(self.w.seed + 91)
        for k, b in enumerate(self._pick(c.get("ponds", 0), c.get("pond_radius", [5, 9]), False, "pond")):
            self.bodies.append(self._carve(b, float(rng.uniform(*c.get("pond_depth", [0.6, 1.2]))), f"pond{k}"))
        self._refresh()

    def carve_puddles(self):
        c = self.cfg
        rng = np.random.default_rng(self.w.seed + 92)
        for k, b in enumerate(self._pick(c.get("puddles", 0), c.get("puddle_radius", [1.0, 2.5]), True, "puddle")):
            self.bodies.append(self._carve(b, float(rng.uniform(*c.get("puddle_depth", [0.08, 0.25]))), f"pud{k}"))
        self.bodies = [b for b in self.bodies if b["area_m2"] > 0.5]
        self._refresh()

    def _refresh(self):
        """Keep slope/curvature/wetness and the terrain model consistent after carving."""
        w = self.w
        w.tm.H = w.H
        w.slope = w.tm.slope_deg()
        w.curv = w.tm.curvature()
        if self.frozen:  # the drivable surface is the ice: slope of the ice-capped surface
            Hs = np.where(np.isnan(self.level), w.H, self.level)
            gy, gx = np.gradient(Hs, w.tm.res)
            w.slope = np.degrees(np.arctan(np.hypot(gx, gy)))
        wetmask = ~np.isnan(self.level)
        self.dist = ndimage.distance_transform_edt(~wetmask) * w.tm.res if wetmask.any() else np.full(w.H.shape, 1e3)
        w.wet = np.maximum(w.wet, 1 - smoothstep(0.0, 3.0, self.dist))
        # wet/muddy bank: width scales with the water body (~0.5 m around puddles, up to 2 m around ponds)
        self.shore = np.zeros(w.H.shape)
        for kind, (a, b) in (("pond", (0.5, 2.0)), ("puddle", (0.1, 0.6))):
            mk = np.zeros(w.H.shape, bool)
            for bd in self.bodies:
                if bd["kind"] == kind:
                    j0, j1, i0, i1 = bd["window"]
                    mk[j0:j1, i0:i1] |= self.level[j0:j1, i0:i1] == bd["level_exact"]
            if mk.any():
                dk = ndimage.distance_transform_edt(~mk) * w.tm.res
                self.shore = np.maximum(self.shore, 1 - smoothstep(a, b, dk))

    # ------------------------------------------------------------------ queries used by the generator
    def pond_mask(self):
        """Cells a robot must avoid (open water deeper than 0.3 m); empty when frozen."""
        if self.frozen:
            return np.zeros(self.w.H.shape, bool)
        return self.depth > 0.3

    def surface_height(self):
        """Height of the drivable / visible surface (ice or ground)."""
        if self.frozen:
            return np.where(np.isnan(self.level), self.w.H, self.level)
        return self.w.H

    def summary(self):
        out = [{k: v for k, v in b.items() if k not in ("window", "level_exact", "shape")} for b in self.bodies]
        return dict(frozen=self.frozen, ponds=sum(b["kind"] == "pond" for b in out),
                    puddles=sum(b["kind"] == "puddle" for b in out),
                    water_area_m2=round(sum(b["area_m2"] for b in out), 1), bodies=out)

    # ------------------------------------------------------------------ textures
    @staticmethod
    def _tile_noise(n, beta, seed):
        rng = np.random.default_rng(seed)
        f = np.fft.fftfreq(n)[:, None] ** 2 + np.fft.fftfreq(n)[None, :] ** 2
        f[0, 0] = 1
        spec = (rng.normal(size=(n, n)) + 1j * rng.normal(size=(n, n))) / f ** (beta / 2)
        spec[0, 0] = 0
        v = np.real(np.fft.ifft2(spec))
        return (v - v.mean()) / (v.std() + 1e-9)

    @classmethod
    def _normal_png(cls, h, strength, path):
        gy, gx = np.gradient(h)
        N = np.stack([-gx * strength, -gy * strength, np.ones_like(h)], -1)
        N /= np.linalg.norm(N, axis=-1, keepdims=True)
        Image.fromarray(((N * 0.5 + 0.5) * 255).astype(np.uint8)).save(path)

    @classmethod
    def textures(cls, tex_dir):
        os.makedirs(tex_dir, exist_ok=True)
        p = {k: f"{tex_dir}/{k.replace('ice_', 'ice4_')}.png" for k in ("ripple_normal", "ice_albedo", "ice_rough", "ice_normal")}
        if all(os.path.exists(v) for v in p.values()):
            return p
        n = 1024
        rip = cls._tile_noise(n, 3.2, 5) + 0.3 * cls._tile_noise(n, 2.2, 6)
        cls._normal_png(rip, 0.6, p["ripple_normal"])
        # clear lake ice ("black ice"): dark, glassy, translucent; faint wind-blown snow dust, white pressure cracks
        # and trapped air bubbles; very low roughness except where dusted
        snow = cls._tile_noise(n, 3.4, 7)
        drift = 0.55 * smoothstep(1.8, 2.8, snow)
        crack = 1 - smoothstep(0.0, 0.035, np.abs(cls._tile_noise(n, 2.6, 8)))
        crack *= smoothstep(-0.5, 0.8, cls._tile_noise(n, 3.0, 11))           # cracks fade in and out
        bub = smoothstep(2.6, 3.4, cls._tile_noise(n, 1.2, 12)) * smoothstep(-0.2, 0.8, cls._tile_noise(n, 3.2, 13))
        ice = np.array([0.075, 0.105, 0.12]) * (0.85 + 0.15 * cls._tile_noise(n, 3.0, 9)[..., None])
        col = ice * (1 - drift[..., None]) + np.array([0.85, 0.88, 0.92]) * drift[..., None]
        col = col * (1 - 0.7 * crack[..., None]) + 0.7 * crack[..., None] * np.array([0.75, 0.82, 0.88])
        col = col * (1 - 0.6 * bub[..., None]) + 0.6 * bub[..., None] * np.array([0.8, 0.86, 0.9])
        Image.fromarray((np.clip(col, 0, 1) * 255).astype(np.uint8)).save(p["ice_albedo"])
        rough = 0.015 + 0.5 * drift + 0.12 * crack
        Image.fromarray((np.clip(rough, 0, 1) * 255).astype(np.uint8), "L").save(p["ice_rough"])
        cls._normal_png(0.4 * snow * drift + 0.35 * crack + 0.05 * cls._tile_noise(n, 3.6, 14), 1.0, p["ice_normal"])
        return p
