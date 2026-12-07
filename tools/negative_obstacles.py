"""Negative obstacles: dry potholes, washouts and ditches carved into the terrain (like the water bodies, without water).

They are part of the terrain mesh, so they collide exactly like the ground (static triangle mesh). Because they lie
below the surrounding ground they are invisible to a planner that only looks for things sticking up, which is the
point: a perception stack must detect the drop (depth / LiDAR returns missing or low) and avoid it.

Config (world yaml):

    negative_obstacles:
      potholes: 6                # round holes with steep walls
      pothole_radius: [0.6, 1.4]
      pothole_depth: [0.35, 0.8]
      ditches: 3                 # elongated trenches laid across a route (forces a detour)
      ditch_length: [4.0, 9.0]
      ditch_width: [0.8, 1.6]
      ditch_depth: [0.4, 1.0]
      route_offset: [0.0, 4.0]   # distance of the centre from a spawn->goal route (m)
      spacing: 10.0              # min distance between two negative obstacles (m)

Each obstacle is recorded in nav/metadata.json -> "negative_obstacles" (kind, xy, yaw_deg, size, depth_m) and its
footprint is marked occupied in nav/occupancy.png.
"""
import math

import numpy as np
from scipy import ndimage


def smoothstep(a, b, x):
    t = np.clip((x - a) / (b - a), 0.0, 1.0)
    return t * t * (3 - 2 * t)


class NegativeObstacles:
    def __init__(self, world):
        self.w = world
        self.cfg = world.cfg.get("negative_obstacles") or {}
        self.items = []
        self.mask = np.zeros(world.H.shape, bool)       # footprint (rim inclusive)
        self.dist = np.full(world.H.shape, 1e3)          # distance to the nearest footprint (m)

    # ------------------------------------------------------------------ placement
    def _candidates(self, rng):
        w = self.w
        res = w.tm.res
        paths = [np.asarray(P) for P in getattr(w, "route_paths", []) if len(P) > 8]
        if not paths:
            return []
        lo, hi = self.cfg.get("route_offset", [0.0, 4.0])
        sx, sy = w.cfg["spawn"]["xy"]
        out = []
        for _ in range(4000):
            P = paths[rng.integers(len(paths))]
            k = int(rng.integers(3, len(P) - 3))
            p = P[k]
            t = P[min(k + 2, len(P) - 1)] - P[max(k - 2, 0)]
            t = t / (np.linalg.norm(t) + 1e-9)
            n = np.array([-t[1], t[0]])
            q = p + n * rng.uniform(lo, hi) * rng.choice([-1, 1])
            if abs(q[0]) > w.half - 8 or abs(q[1]) > w.half - 8:
                continue
            if math.hypot(q[0] - sx, q[1] - sy) < w.cfg["spawn"]["size"] / 2 + 10:
                continue
            if any(math.hypot(q[0] - g[0], q[1] - g[1]) < 8 for g in w.cfg["goals"]):
                continue
            i, j = int((q[0] + w.half) / res), int((q[1] + w.half) / res)
            if w.slope[j, i] > 12 or w.water.dist[j, i] < 4.0:
                continue
            out.append((q, t))
        return out

    def carve(self):
        c = self.cfg
        if not c:
            return
        w = self.w
        rng = np.random.default_rng(w.seed + 97)
        cand = self._candidates(rng)
        spacing = c.get("spacing", 10.0)
        plan = ["ditch"] * int(c.get("ditches", 0)) + ["pothole"] * int(c.get("potholes", 0))
        used = []
        for kind in plan:
            for q, t in cand:
                if all(np.hypot(*(q - u)) >= spacing for u in used):
                    used.append(q)
                    self._carve_one(kind, q, t, rng)
                    break
        if self.items:
            self.dist = ndimage.distance_transform_edt(~self.mask) * w.tm.res
            w.water._refresh()                      # slope / curvature / wetness follow the new ground
        w.neg = self

    def _carve_one(self, kind, q, t, rng):
        w = self.w
        res = w.tm.res
        c = self.cfg
        if kind == "pothole":
            R = float(rng.uniform(*c.get("pothole_radius", [0.6, 1.4])))
            depth = float(rng.uniform(*c.get("pothole_depth", [0.35, 0.8])))
            L, Wd, yaw = 2 * R, 2 * R, float(rng.uniform(0, 360))
        else:
            L = float(rng.uniform(*c.get("ditch_length", [4.0, 9.0])))
            Wd = float(rng.uniform(*c.get("ditch_width", [0.8, 1.6])))
            depth = float(rng.uniform(*c.get("ditch_depth", [0.4, 1.0])))
            # across the route, +-25 deg
            yaw = math.degrees(math.atan2(t[1], t[0])) + 90 + float(rng.uniform(-25, 25))
        a = math.radians(yaw)
        ax, ay = math.cos(a), math.sin(a)
        ext = 0.5 * max(L, Wd) + 1.5
        i0, i1 = int((q[0] - ext + w.half) / res), int((q[0] + ext + w.half) / res) + 2
        j0, j1 = int((q[1] - ext + w.half) / res), int((q[1] + ext + w.half) / res) + 2
        i0, j0 = max(i0, 0), max(j0, 0)
        X = w.X[j0:j1, i0:i1] - q[0]
        Y = w.Y[j0:j1, i0:i1] - q[1]
        u = X * ax + Y * ay                     # along the long axis
        v = -X * ay + Y * ax
        hw = 0.5 * Wd
        hl = max(0.5 * L - hw, 0.0)
        # capsule (stadium) distance, with a noisy, natural outline
        d = np.hypot(np.clip(np.abs(u) - hl, 0, None), v)
        wob = 0.12 * hw * w.nf.fbm(f"neg{len(self.items)}", w.X[j0:j1, i0:i1], w.Y[j0:j1, i0:i1], 1.2, octaves=2)
        d = d + wob
        # steep walls (about 60-70 deg on the 0.25 m grid), slightly rounded floor
        prof = 1.0 - smoothstep(hw - 0.22, hw + 0.08, d)
        floor = depth * (0.85 + 0.15 * (1 - (d / max(hw, 1e-3)) ** 2).clip(0, 1))
        cut = prof * floor
        H0 = w.H[j0:j1, i0:i1]
        rim = float(np.percentile(H0[(d > hw + 0.3) & (d < hw + 1.2)], 50)) if np.any((d > hw + 0.3) & (d < hw + 1.2)) \
            else float(H0.mean())
        newH = np.where(prof > 0, np.minimum(H0, rim - cut), H0)
        w.H[j0:j1, i0:i1] = newH
        foot = d < hw + 0.1
        self.mask[j0:j1, i0:i1] |= foot
        self.items.append(dict(kind=kind, xy=[round(float(q[0]), 2), round(float(q[1]), 2)], yaw_deg=round(yaw % 360, 1),
                               size_m=[round(L, 2), round(Wd, 2)], depth_m=round(depth, 2),
                               rim_z=round(rim, 3), floor_z=round(rim - depth, 3)))

    # ------------------------------------------------------------------ queries
    def occupied(self, X, Y):
        """Footprint at world points (for occupancy / scatter exclusion)."""
        return self.w.tm.grid_sample(self.mask.astype(float), X, Y) > 0.2

    def summary(self):
        return self.items
