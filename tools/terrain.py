"""Heightfield synthesis for the off-road worlds.

Pipeline (all in metres, Z-up, world origin at the map centre):
  1. analytic height  h0(x,y): domain-warped fBm + ridged multifractal + hills + Worley mounds/depressions
                               + optional terraces/embankments + detail + micro roughness
  2. stream-power erosion at 1 m (D8 flow accumulation) -> gullies / drainage channels, wetness map
  3. thermal erosion (talus angle) at grid resolution  -> realistic scree slopes, no spikes
  4. spawn pad flattening (smooth blend)
The skirt uses h0 (no erosion); erosion deltas fade to 0 over the last `edge_blend` metres of the map so
the two surfaces meet without a seam.
"""
import numpy as np
from scipy import ndimage

from noise import NoiseField, smoothstep


class TerrainModel:
    def __init__(self, cfg, seed):
        self.cfg = cfg
        self.nf = NoiseField(seed)
        self.size = cfg.get("size", 200.0)
        self.res = cfg.get("res", 0.25)
        self.half = self.size / 2

    # ------------------------------------------------------------------------------------------
    def h0(self, x, y):
        c, nf = self.cfg, self.nf
        wx, wy = nf.warp("warp", x, y, c.get("warp_scale", 90.0), c.get("warp_strength", 20.0))
        h = np.zeros(np.broadcast(x, y).shape)
        b = c.get("base", {})
        if b:
            h += b["amp"] * nf.fbm("base", wx, wy, b["scale"], octaves=b.get("octaves", 5), gain=b.get("gain", 0.5))
        r = c.get("ridged", {})
        if r and r.get("amp", 0):
            rr = nf.ridged("ridged", wx, wy, r["scale"], octaves=r.get("octaves", 5), sharp=r.get("sharp", 2.0))
            mask = 0.5 + 0.5 * nf.fbm("ridgemask", x, y, r.get("mask_scale", 150.0), octaves=2)
            h += r["amp"] * (rr - 0.35) * (0.4 + 0.6 * mask)
        hl = c.get("hills", {})
        if hl:
            h += hl["amp"] * nf.fbm("hills", wx * 1.1, wy * 0.9, hl["scale"], octaves=hl.get("octaves", 4))
        m = c.get("mounds", {})
        if m:
            # Worley-based mounds (+) and depressions (-), patchy via a presence mask
            d = nf.cellular("mounds", wx, wy, m["cell"])
            bump = np.exp(-(d / m["radius"]) ** 2)
            sn = np.tanh(4.0 * (nf.fbm("moundsign", x, y, m["cell"] * 3.0, octaves=2) - m.get("depression_bias", 0.0)))
            sign = np.where(sn > 0, sn, 0.7 * sn)  # smooth transition mound <-> depression
            pres = smoothstep(-0.2, 0.4, nf.fbm("moundmask", x, y, m.get("mask_scale", 60.0), octaves=3))
            h += m["amp"] * bump * sign * pres
        t = c.get("terraces", {})
        if t:
            # embankments / small ledges: quantize a smooth field with soft steps, masked locally
            f = h / t["step"]
            q = np.floor(f) + smoothstep(0.5 - t.get("softness", 0.15), 0.5 + t.get("softness", 0.15), f - np.floor(f))
            tm = smoothstep(0.1, 0.5, nf.fbm("terrmask", x, y, t.get("mask_scale", 70.0), octaves=3))
            h = h * (1 - tm * t.get("strength", 0.6)) + q * t["step"] * tm * t.get("strength", 0.6)
        de = c.get("detail", {})
        if de:
            h += de["amp"] * nf.fbm("detail", x, y, de["scale"], octaves=4)
        mi = c.get("micro", {})
        if mi:
            h += mi["amp"] * nf.fbm("micro", x, y, mi["scale"], octaves=3)
        # global relief factor (<1 flattens every noise term; keeps robots from tipping over)
        return h * c.get("relief", 1.0) + c.get("offset", 0.0)

    # ------------------------------------------------------------------------------------------
    @staticmethod
    def flow_accumulation(H, cell):
        """D8 flow accumulation (contributing area, m^2) and receiver slopes."""
        n, m = H.shape
        Hp = np.pad(H, 1, mode="edge")
        offs = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
        best = np.zeros_like(H)
        rec = -np.ones(H.shape, np.int64)
        idx = np.arange(n * m).reshape(n, m)
        idxp = np.pad(idx, 1, mode="edge")
        for di, dj in offs:
            nb = Hp[1 + di:1 + di + n, 1 + dj:1 + dj + m]
            dist = cell * (np.sqrt(2) if di and dj else 1.0)
            s = (H - nb) / dist
            better = s > best
            best = np.where(better, s, best)
            rec = np.where(better, idxp[1 + di:1 + di + n, 1 + dj:1 + dj + m], rec)
        A = np.full(n * m, cell * cell)
        order = np.argsort(-H.ravel(), kind="stable")
        recf = rec.ravel()
        for i in order:
            r = recf[i]
            if r >= 0:
                A[r] += A[i]
        return A.reshape(n, m), best

    def erode(self, H1, cell):
        """Stream-power channel incision on a coarse grid; returns height delta (<= 0) and wetness [0,1]."""
        e = self.cfg.get("erosion", {})
        H = H1.copy()
        A = None
        for _ in range(e.get("iters", 4)):
            A, S = self.flow_accumulation(H, cell)
            inc = e.get("k", 0.002) * A ** 0.5 * np.minimum(S, 1.0)
            inc = np.minimum(inc, e.get("max_cut", 0.6))
            H -= inc
            H = ndimage.gaussian_filter(H, 0.35)  # keep channels smooth / stable
        dH = np.minimum(H - H1, 0)
        dH = ndimage.gaussian_filter(dH, e.get("width_m", 1.2) / cell)  # gullies 2-4 m wide, no knife cuts
        A, _ = self.flow_accumulation(H1 + dH, cell)
        wet = np.log10(A)
        wet = (wet - np.percentile(wet, 50)) / (np.percentile(wet, 99.5) - np.percentile(wet, 50) + 1e-9)
        return dH, np.clip(wet, 0, 1)

    @staticmethod
    def thermal(H, cell, talus_deg, iters):
        tal = np.tan(np.radians(talus_deg)) * cell
        for _ in range(iters):
            moved = np.zeros_like(H)
            for ax, sh in ((0, 1), (0, -1), (1, 1), (1, -1)):
                nb = np.roll(H, sh, axis=ax)
                d = H - nb - tal
                m = np.where(d > 0, d * 0.12, 0.0)
                moved -= m
                moved += np.roll(m, -sh, axis=ax)
            # no transport across the wrap-around border
            moved[0, :] = moved[-1, :] = 0
            moved[:, 0] = moved[:, -1] = 0
            H = H + moved
        return H

    # ------------------------------------------------------------------------------------------
    def build(self, spawn_xy, spawn_size, pads=()):
        n = int(round(self.size / self.res)) + 1
        xs = np.linspace(-self.half, self.half, n)
        X, Y = np.meshgrid(xs, xs, indexing="xy")  # H[row=j(y), col=i(x)]
        H0 = self.h0(X, Y)
        # --- erosion at 1 m --------------------------------------------------------------------
        c1 = 1.0
        n1 = int(self.size / c1) + 1
        x1 = np.linspace(-self.half, self.half, n1)
        X1, Y1 = np.meshgrid(x1, x1, indexing="xy")
        H1 = self.h0(X1, Y1)
        dH1, wet1 = self.erode(H1, c1) if self.cfg.get("erosion") else (np.zeros_like(H1), np.zeros_like(H1))
        zoom = (n - 1) / (n1 - 1)
        dH = ndimage.zoom(dH1, zoom, order=3)[:n, :n]
        wet = np.clip(ndimage.zoom(wet1, zoom, order=1)[:n, :n], 0, 1)
        # fade erosion out toward the border so the skirt (uneroded h0) meets seamlessly
        eb = self.cfg.get("edge_blend", 8.0)
        edge = np.minimum(self.half - np.abs(X), self.half - np.abs(Y))
        fade = smoothstep(0.0, eb, edge)
        H = H0 + dH * fade
        th = self.cfg.get("thermal")
        if th:
            Ht = self.thermal(H, self.res, th["talus_deg"], th.get("iters", 25))
            H = H * (1 - fade) + Ht * fade
        # --- spawn / goal pads -----------------------------------------------------------------
        for (px, py, ps, falloff) in [(spawn_xy[0], spawn_xy[1], spawn_size, 8.0)] + list(pads):
            d = np.maximum(np.abs(X - px) - ps / 2, np.abs(Y - py) - ps / 2)
            w = 1.0 - smoothstep(0.0, falloff, d)
            inner = (np.abs(X - px) <= ps / 2) & (np.abs(Y - py) <= ps / 2)
            target = float(np.median(H[inner]))
            # keep a little natural micro relief on the pad (2 cm)
            H = H * (1 - w) + (target + 0.02 * self.nf.fbm("padmicro", X, Y, 1.5, octaves=2)) * w
        self.xs, self.H, self.wet = xs, H, wet
        return xs, H, wet

    # ------------------------------------------------------------------------------------------
    def height_at(self, x, y):
        """Exact height on the triangulated grid mesh (same diagonal split as the USD mesh)."""
        xs, H, r = self.xs, self.H, self.res
        n = len(xs)
        fx = (np.asarray(x, float) + self.half) / r
        fy = (np.asarray(y, float) + self.half) / r
        i = np.clip(np.floor(fx).astype(int), 0, n - 2)
        j = np.clip(np.floor(fy).astype(int), 0, n - 2)
        u = np.clip(fx - i, 0, 1)
        v = np.clip(fy - j, 0, 1)
        h00 = H[j, i]
        h10 = H[j, i + 1]
        h01 = H[j + 1, i]
        h11 = H[j + 1, i + 1]
        # quad split along (i,j)-(i+1,j+1): lower triangle u>=v
        lower = u >= v
        hl = h00 + u * (h10 - h00) + v * (h11 - h10)
        hu = h00 + v * (h01 - h00) + u * (h11 - h01)
        return np.where(lower, hl, hu)

    def normal_at(self, x, y, eps=0.3):
        hx = (self.height_at(x + eps, y) - self.height_at(x - eps, y)) / (2 * eps)
        hy = (self.height_at(x, y + eps) - self.height_at(x, y - eps)) / (2 * eps)
        nrm = np.stack([-hx, -hy, np.ones_like(hx)], -1)
        return nrm / np.linalg.norm(nrm, axis=-1, keepdims=True)

    def slope_deg(self):
        gy, gx = np.gradient(self.H, self.res)
        return np.degrees(np.arctan(np.hypot(gx, gy)))

    def curvature(self, sigma_m=2.0):
        Hs = ndimage.gaussian_filter(self.H, sigma_m / self.res)
        return ndimage.laplace(Hs) / self.res ** 2  # >0 concave (valleys), <0 convex (ridges)

    def grid_sample(self, field, x, y):
        """Bilinear sample of a grid field (same layout as H) at world xy."""
        n = len(self.xs)
        shp = np.shape(x)
        fx = np.clip((np.atleast_1d(np.asarray(x, float)).ravel() + self.half) / self.res, 0, n - 1.0001)
        fy = np.clip((np.atleast_1d(np.asarray(y, float)).ravel() + self.half) / self.res, 0, n - 1.0001)
        out = ndimage.map_coordinates(field, [fy, fx], order=1, mode="nearest")
        return out.reshape(shp) if shp else float(out[0])
