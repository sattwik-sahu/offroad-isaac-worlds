"""Easter eggs: user-supplied character models (assets/packs/animals/*.usdz) placed beside the tour path, with motion.

Rigged models get a baked, looping UsdSkel animation (their own idle clip where they have one, plus procedural
layers from char_rig.ProcRig: leg swing while walking, head/neck sway, head lift, tail swish, arm beats); the root
moves along keyframed paths. Everything is visual only (no colliders, not in the occupancy map). Instances under a
character's footprint are removed so nothing intersects it.

Config (per world):
  easter_eggs:
    enabled: true            # false -> no layer
    items:
      - {kind: alligators, ponds: 2, per_pond: 2}                       # W1: patrol the larger ponds' shores, roar
      - {kind: madagascar_trio, route_frac: 0.45, offset: 9.0}          # W2: lion, zebra, giraffe
      - {kind: kong, route_frac: 0.55, offset: 22.0, height: 14.0}      # W3
      - {kind: dinosaurs, route_frac: 0.5, offset: 14.0}                # W4: T. rex paces, brontosaurus browses
      - {kind: delorean, route_frac: 0.5, offset: 9.0}                  # W5: half-buried in a sand drift
      - {kind: penguins_moose, route_frac: 0.6, offset: 10.0}           # W6
The loop is 20 s (24 fps time codes); the root stage's time range is set to it.
"""
import math
import os

import numpy as np
from pxr import Gf, Usd, UsdGeom

from collision_proxies import add_proxy  # noqa: E402
from char_rig import Model, PoseSolver, ProcRig, mix_pose, qaxis, qmul, write_anim

FPS = 24
LOOP_S = 20.0
NF = int(LOOP_S * FPS)

# file, size target (m) and the model axis it applies to (1 = Y height, 2 = Z length), upright (biped) rig
CHARS = {
    "alligator": ("alligator.usdz", 3.4, 2, False),
    "alex": ("madagascar-alex.usdz", 1.7, 1, True),
    "marty": ("madagascar-marty.usdz", 2.0, 1, False),
    "melman": ("madagascar-melman.usdz", 4.2, 1, False),
    "kong": ("king-kong.usdz", 14.0, 1, True),
    "trex": ("jurassic-park-trex.usdz", 12.0, 2, False),
    "bronto": ("jurassic-park-brontosaurus.usdz", 20.0, 2, False),
    "skipper": ("madagascar-skipper.usdz", 0.75, 1, True),
    "kowalski": ("madagascar-kowalski.usdz", 0.85, 1, True),
    "private": ("madagascar-private.usdz", 0.7, 1, True),
    # converted from the user's GLB (all clips kept, root motion on RigRoot_01): assets/characters/moose
    "moose": (os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "characters", "moose",
                           "moose.usd"), 2.3, 2, False),                                 # Z-up, faces -Y
    "delorean": ("parzival-delorean.usdz", 4.2, 2, False),
    "gloria": ("madagascar-gloria.usdz", 1.9, 1, True),
    # converted from the user's GLB (all 15 clips kept): assets/characters/spinosaurus (tools/convert_glb.py)
    "spino": (os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "characters", "spinosaurus",
                           "jurassic-park-spinosaurus.usd"), 13.0, 1, False),   # Z-up, faces -Y (see ZUP)
    "manny": ("ice-age-manny.usdz", 4.3, 1, False),
    "ellie": ("ice-age-ellie.usdz", 3.8, 1, False),
    "diego": ("ice-age-diego.usdz", 1.25, 1, False),
    "banana": ("banana.usdz", 3.0, 0, False),
    "peeled_banana": ("peeled-banana.usdz", 1.8, 1, False),
}
_MODELS = {}


CLIP0 = {"spino": "Idle", "moose": "Stand_Breathing_01"}
ZUP_NEG_Y = {"spino", "moose"}       # models authored Z-up and facing -Y (converted GLB) instead of Y-up facing +Z   # clip that defines the measured rest pose of multi-clip models


def model(name):
    if name not in _MODELS:
        _MODELS[name] = Model(os.path.normpath(CHARS[name][0]) if os.path.isabs(CHARS[name][0]) else CHARS[name][0],
                              clip=CLIP0.get(name))
    return _MODELS[name]


def _smooth(x, k=6):
    if k <= 1:
        return x
    ker = np.ones(k) / k
    xp = np.concatenate([x[-k:], x, x[:k]], 0)
    return np.convolve(xp, ker, "same")[k:-k]


def smoothstep(a, b, x):
    t = np.clip((np.asarray(x, float) - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def pulse(t, t0, t1, ramp=0.5):
    """0 -> 1 -> 0 window over [t0, t1] with smooth ramps."""
    return smoothstep(t0, t0 + ramp, t) * (1 - smoothstep(t1 - ramp, t1, t))


class EasterEggs:
    def __init__(self, world):
        self.w = world
        cfg = world.cfg.get("easter_eggs") or {}
        if isinstance(cfg, list):
            cfg = dict(enabled=True, items=cfg)
        self.enabled = bool(cfg.get("enabled", False)) and bool(cfg.get("items"))
        from char_rig import ANIMAL_DIR
        if self.enabled and not os.path.isdir(ANIMAL_DIR):
            print(f"[gen] easter eggs: enabled in the config but {ANIMAL_DIR} is missing "
                  f"(pixi run fetch-assets --with characters) -> building without them", flush=True)
            self.enabled = False
        self.items = cfg.get("items", []) if self.enabled else []
        self.placed = []      # for metadata / tour: kind, xy, z, height
        self.plans = []       # (fn, item, state) prepared in place(), written in write()
        self.clear = []       # (x, y, r) discs cleared of vegetation / rocks
        self.blocks = []      # (x, y, r) discs the tour camera keeps out of (characters and their walking lines)

    # ------------------------------------------------------------------ path frames
    def _path(self):
        p = getattr(self.w, "tour_path", None)
        if p is None or len(p) < 2:
            r = max(self.w.route_paths, key=len)
            p = np.asarray(r, float)
        p = np.asarray(p, float)
        d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
        return p, d

    def _frame(self, frac):
        p, d = self._path()
        s = frac * d[-1]
        x, y = np.interp(s, d, p[:, 0]), np.interp(s, d, p[:, 1])
        s0, s1 = max(s - 5, 0), min(s + 5, d[-1])
        t = np.array([np.interp(s1, d, p[:, 0]) - np.interp(s0, d, p[:, 0]),
                      np.interp(s1, d, p[:, 1]) - np.interp(s0, d, p[:, 1])])
        t /= np.linalg.norm(t) + 1e-9
        return np.array([x, y]), t, np.array([-t[1], t[0]])

    def _path_dist(self, q):
        p, _ = self._path()
        return float(np.min(np.linalg.norm(p - np.asarray(q)[None], axis=1)))

    def _ok(self, q, rad, allow_water=False):
        w = self.w
        if abs(q[0]) > w.half - rad - 2 or abs(q[1]) > w.half - rad - 2:
            return False
        sx, sy = w.cfg["spawn"]["xy"]
        if max(abs(q[0] - sx), abs(q[1] - sy)) < w.cfg["spawn"]["size"] / 2 + rad + 2:
            return False
        if any(math.hypot(q[0] - g[0], q[1] - g[1]) < rad + 3 for g in w.cfg["goals"]):
            return False
        res = w.tm.res
        a0, a1 = int((q[0] - rad + w.half) / res), int((q[0] + rad + w.half) / res) + 1
        b0, b1 = int((q[1] - rad + w.half) / res), int((q[1] + rad + w.half) / res) + 1
        win = (slice(max(b0, 0), b1), slice(max(a0, 0), a1))
        if not allow_water and (~np.isnan(w.water.level[win])).any():
            return False
        if np.percentile(w.slope[win], 90) > 18:
            return False
        return True

    def _spot(self, frac, offset, rad, allow_water=False):
        for extra in (0, 2, 4, 7, 10, 14):
            for df in (0.0, 0.05, -0.05, 0.1, -0.1, 0.15, -0.15):
                p, t, n = self._frame(min(max(frac + df, 0.08), 0.92))
                for side in (1, -1):
                    q = p + side * (offset + extra) * n
                    if self._ok(q, rad, allow_water) and self._path_dist(q) > min(offset, rad + 3) * 0.8:
                        return q, t, side * n
        p, t, n = self._frame(frac)
        return p + (offset + 14) * n, t, n

    def _z(self, x, y):
        H = self.w.water.surface_height()
        res, half = self.w.tm.res, self.w.half
        i = int(np.clip(round((x + half) / res), 0, H.shape[1] - 1))
        j = int(np.clip(round((y + half) / res), 0, H.shape[0] - 1))
        return float(H[j, i])

    @staticmethod
    def _keys(keys):
        """keys: (t_s, x, y, yaw_deg) -> per-frame x, y, yaw (linear)."""
        t = np.array([k[0] for k in keys]) * FPS
        f = np.arange(NF)
        yaw = np.degrees(np.unwrap(np.radians([k[3] for k in keys])))
        return (np.interp(f, t, [k[1] for k in keys]), np.interp(f, t, [k[2] for k in keys]), np.interp(f, t, yaw))

    def _ground(self, x, y, sink=0.0):
        return np.array([self._z(a, b) for a, b in zip(x, y)]) - sink

    # ------------------------------------------------------------------ USD helpers
    def _char(self, st, ppath, name, layer_file, size=None):
        m = model(name)
        _, tgt, ax, _ = CHARS[name]
        s = float((size or tgt) / max(m.size[ax], 1e-9))
        root = UsdGeom.Xform.Define(st, ppath)
        ops = (root.AddTranslateOp(), root.AddRotateZOp(), root.AddRotateXOp(opSuffix="roll"),
               root.AddRotateYOp(opSuffix="pitch"))
        mdl = UsdGeom.Xform.Define(st, ppath + "/Model")
        if name in ZUP_NEG_Y:
            mdl.AddRotateZOp().Set(90.0)
            mdl.AddScaleOp().Set(Gf.Vec3f(s, s, s))
            mdl.AddTranslateOp().Set(Gf.Vec3d(-(m.mn[0] + m.mx[0]) / 2, -(m.mn[1] + m.mx[1]) / 2, -m.mn[2]))
        else:
            mdl.AddRotateZOp().Set(90.0)
            mdl.AddRotateXOp().Set(90.0)
            mdl.AddScaleOp().Set(Gf.Vec3f(s, s, s))
            mdl.AddTranslateOp().Set(Gf.Vec3d(-(m.mn[0] + m.mx[0]) / 2, -m.mn[1], -(m.mn[2] + m.mx[2]) / 2))
        mdl.GetPrim().GetReferences().AddReference(os.path.relpath(m.path, os.path.dirname(layer_file)))
        # invisible kinematic box colliders that ride on the animation: vehicles are always stopped by the animal
        zup = name in ZUP_NEG_Y
        length_axis, up_axis = (1, 2) if zup else (2, 1)
        n_seg = 6 if m.size[length_axis] * s > 8.0 else 4 if m.size[length_axis] * s > 1.5 else 2
        add_proxy(st, ppath, ppath + "/Model", m.rest_pts, length_axis, up_axis, n_seg)
        return ops, m, s

    @staticmethod
    def _motion(ops, x, y, z, yaw, roll=None, pitch=None):
        tr, rz, rx, ry = ops
        span = 360.0 * round((yaw[-1] - yaw[0]) / 360.0)
        for f in range(NF + 1):
            k = f % NF
            tr.Set(Gf.Vec3d(float(x[k]), float(y[k]), float(z[k])), f)
            rz.Set(float(yaw[k] + (span if f == NF else 0.0)), f)
            rx.Set(float(roll[k]) if roll is not None else 0.0, f)
            ry.Set(float(pitch[k]) if pitch is not None else 0.0, f)

    @staticmethod
    def _static(ops, x, y, z, yaw, roll=0.0, pitch=0.0):
        tr, rz, rx, ry = ops
        tr.Set(Gf.Vec3d(float(x), float(y), float(z)))
        rz.Set(float(yaw))
        rx.Set(float(roll))
        ry.Set(float(pitch))

    def _anim(self, st, ppath, name, **kw):
        m = model(name)
        rig = ProcRig(m, upright=CHARS[name][3])
        base = None
        if m.has_clip():
            t0, t1 = m.clip_times[0], m.clip_times[-1]
            dur = (t1 - t0) / m.clip_tcps
            times = np.array(m.clip_times)

            def base(ts):
                tc = t0 + (ts % dur) * m.clip_tcps
                k = int(np.argmin(np.abs(times - tc)))
                return m.sample_clip(times[k])
        Rs, Ts, Ss = rig.bake(NF, FPS, base_frames=base, **kw)
        skel_rel = m.rel(m.skel)
        st.OverridePrim(f"{ppath}/Model/{skel_rel}")
        anim = write_anim(st, f"{ppath}/Model/{skel_rel.rsplit('/', 1)[0]}/EggAnim", m.joints, Rs, Ts, Ss)
        from pxr import UsdSkel
        UsdSkel.BindingAPI.Apply(st.GetPrimAtPath(f"{ppath}/Model/{skel_rel}")).CreateAnimationSourceRel().SetTargets(
            [anim.GetPath()])

    def _clear(self, x, y, r):
        self.clear.append((float(x), float(y), float(r)))

    # ------------------------------------------------------------------ terrain (before surfaces / scatter)
    def terrain_mods(self):
        """W5 DeLorean: a wind-blown sand drift piled against (and over) the car."""
        self.sand = np.zeros(self.w.H.shape)
        for it in self.items:
            if it["kind"] != "delorean":
                continue
            w = self.w
            r = max(w.route_paths, key=len)
            p = np.asarray(r, float)
            d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
            best = None
            for frac in (it.get("route_frac", 0.5), 0.4, 0.6, 0.3, 0.7):
                s = frac * d[-1]
                c = np.array([np.interp(s, d, p[:, 0]), np.interp(s, d, p[:, 1])])
                k = int(np.searchsorted(d, s))
                tv = p[min(k + 4, len(p) - 1)] - p[max(k - 4, 0)]
                tv /= np.linalg.norm(tv) + 1e-9
                n = np.array([-tv[1], tv[0]])
                for side in (1, -1):
                    q = c + side * it.get("offset", 9.0) * n
                    if self._ok(q, 5.0):
                        best = (q, tv)
                        break
                if best:
                    break
            q, tv = best if best else (c + 12 * n, tv)
            yaw = math.degrees(math.atan2(tv[1], tv[0])) + it.get("yaw_off", 35.0)
            a = math.radians(yaw)
            fx, fy = math.cos(a), math.sin(a)
            X, Y = w.X - q[0], w.Y - q[1]
            u = X * fx + Y * fy                    # along the car
            v = -X * fy + Y * fx                   # across
            # the drift piles against the windward flank and spills over the bonnet; the lee side and the roof stay
            # exposed (car body ~1.2 m tall, sunk ~0.25 m)
            dh = it.get("drift_h", 0.7)
            mound = (dh * np.exp(-((u - 0.8) / 2.6) ** 2 - ((v - 1.3) / 1.5) ** 2)          # windward flank
                     + 0.75 * dh * np.exp(-((u - 2.4) / 1.1) ** 2 - (v / 1.3) ** 2)        # over the bonnet
                     + 0.45 * dh * np.exp(-((u + 1.0) / 3.5) ** 2 - ((v - 3.4) / 2.2) ** 2)  # tail of the drift
                     + 0.25 * dh * np.exp(-(u / 3.0) ** 2 - ((v + 1.4) / 1.0) ** 2))       # thin skirt on the lee side
            mound *= 1.0 + 0.08 * w.nf.fbm("drift", w.X, w.Y, 1.5, octaves=2)
            z0 = float(w.tm.height_at(q[0], q[1]))
            w.H += mound
            w.tm.H = w.H
            w.slope = w.tm.slope_deg()
            self.sand = np.maximum(self.sand, smoothstep(0.05, 0.3, mound))
            self.delorean = dict(xy=q, yaw=yaw, z=z0 - it.get("sink", 0.25), item=it)

    # ------------------------------------------------------------------ placement (after scatter + tour path)
    def place(self):
        for it in self.items:
            getattr(self, "_p_" + it["kind"])(it)
        # remove vegetation / rocks / debris intersecting the characters
        if self.clear:
            C = np.array(self.clear)

            def keep(t, r0=0.0):
                return not np.any(np.hypot(C[:, 0] - t[0], C[:, 1] - t[1]) < C[:, 2] + r0)
            w = self.w
            n0 = len(w.instances) + len(w.debris) + len(w.groundcover)
            w.instances = [r for r in w.instances if keep(r["t"], 0.3 * r.get("fr", 0.0))]
            w.debris = [r for r in w.debris if keep(r["t"])]
            w.groundcover = [r for r in w.groundcover if keep(r["t"])]
            self.removed = n0 - len(w.instances) - len(w.debris) - len(w.groundcover)

    # W1 -------------------------------------------------------------
    def _shore_arc(self, b, span_deg, extra, toward_path=True, side=0):
        """Points on a ring `extra` m outside the waterline of body b, spanning span_deg degrees, starting at the
        shore point nearest the tour path (side: +1 / -1 = which way round the arc goes)."""
        th, rb = self.w.water.outline(b, 1.0, 180)
        cx, cy = b["xy"]
        sx, sy = cx + np.cos(th) * (rb + extra), cy + np.sin(th) * (rb + extra)
        p, _ = self._path()
        dd = np.min(np.hypot(sx[:, None] - p[None, :, 0], sy[:, None] - p[None, :, 1]), axis=1)
        n = max(int(span_deg / 2), 3)
        sgn = side or 1
        # start as near the path as possible while the whole walk stays >= 5 m from it
        best = None
        for k0 in np.argsort(dd):
            idx = [(int(k0) + sgn * (3 + q)) % len(th) for q in range(n)]
            if dd[idx].min() >= 5.0:
                best = idx
                break
        idx = best or [(int(np.argmax(dd)) + sgn * q) % len(th) for q in range(n)]
        return sx[idx], sy[idx]

    def _p_alligators(self, it):
        w = self.w

        def edge(b):
            return self._path_dist(b["xy"]) - b["radius"]
        ponds = sorted([b for b in w.water.bodies if b["kind"] == "pond"], key=edge)[:it.get("ponds", 2)]
        puds = sorted([b for b in w.water.bodies if b["kind"] == "puddle" and b["radius"] >= 1.0
                       and all(math.hypot(b["xy"][0] - q["xy"][0], b["xy"][1] - q["xy"][1]) > q["radius"] + 8 for q in ponds)],
                      key=edge)
        chosen = [(b, it.get("per_pond", 2), 50.0, 1.6) for b in ponds]
        picked = []
        for b in puds:
            if len(picked) >= it.get("puddles", 2):
                break
            if all(math.hypot(b["xy"][0] - q["xy"][0], b["xy"][1] - q["xy"][1]) > 12 for q in picked):
                picked.append(b)
        chosen += [(b, 1, 80.0, 1.3) for b in picked]
        k = 0
        for b, nper, span, extra in chosen:
            for j in range(nper):
                k += 1
                px, py = self._shore_arc(b, span, extra, side=(1 if j % 2 == 0 else -1))
                for x_, y_ in zip(px[::3], py[::3]):
                    self._clear(x_, y_, 1.4)
                    self.blocks.append((float(x_), float(y_), 2.4))
                self.plans.append((self._w_alligator, it, dict(name=f"Alligator_{k}", px=px, py=py, phase=3.3 * k,
                                                               pond=np.array(b["xy"]))))
                m_ = len(px) // 3
                self.placed.append(dict(kind="alligator", xy=[float(px[m_]), float(py[m_])],
                                        z=self._z(px[m_], py[m_]), height=0.8, view=(j == 0)))

    def _w_alligator(self, st, it, s, lf):
        px, py = s["px"], s["py"]
        L = len(px)
        f = np.arange(NF) / FPS
        # walk along the shore 0-6 s, stop and roar 7-9 s, walk back 10-16 s, bask 16-20 s (phase-shifted)
        tt = (f + s["phase"]) % LOOP_S
        prog = np.interp(tt, [0, 6, 10, 16, 20], [0, 1, 1, 0, 0])
        prog = _smooth(prog, 12)
        fi = prog * (L - 1)
        x = np.interp(fi, np.arange(L), px)
        y = np.interp(fi, np.arange(L), py)
        dx, dy = np.gradient(x), np.gradient(y)
        moving = np.hypot(dx, dy) > 1e-3
        head = np.degrees(np.arctan2(dy, dx))
        to_water = np.degrees(np.arctan2(s["pond"][1] - y, s["pond"][0] - x))
        yaw = np.where(moving, head, to_water)
        yaw = np.degrees(np.unwrap(np.radians(yaw)))
        yaw = _smooth(yaw, 10)
        roar = pulse(tt, 6.6, 9.4, 0.4)
        ops, _, _ = self._char(st, f"/World/EasterEggs/{s['name']}", "alligator", lf)
        self._motion(ops, x, y, self._ground(x, y, 0.03), yaw)
        dp = np.abs(np.gradient(prog))
        gate = smoothstep(0.0, 0.3 * max(dp.max(), 1e-9), dp)
        self._anim(st, f"/World/EasterEggs/{s['name']}", "alligator", legs=(22.0, 1.3, gate), sway=10.0,
                   nod=-28.0 * roar, tail=14.0)

    # W2 -------------------------------------------------------------
    def _p_madagascar_trio(self, it):
        c, t, v = self._spot(it.get("route_frac", 0.45), it.get("offset", 9.0), 6.0)
        self._clear(*c, 7.5)
        self.blocks.append((float(c[0]), float(c[1]), 7.0))
        self.plans.append((self._w_trio, it, dict(c=c, t=t, v=v)))
        self.placed.append(dict(kind="madagascar_gang", xy=[float(c[0]), float(c[1])], z=self._z(*c), height=3.0,
                                view=True))

    def _w_trio(self, st, it, s, lf):
        c, t, v = s["c"], s["t"], s["v"]
        face = math.degrees(math.atan2(-v[1], -v[0]))
        f = np.arange(NF) / FPS
        # Alex: front and centre, shows off (sways, beats his chest, turns side to side)
        q = c - 1.0 * v
        ops, _, _ = self._char(st, "/World/EasterEggs/Alex", "alex", lf)
        self._motion(ops, np.full(NF, q[0]), np.full(NF, q[1]), np.full(NF, self._z(*q) - 0.02),
                     face + 25 * np.sin(2 * np.pi * f / 10.0))
        self._anim(st, "/World/EasterEggs/Alex", "alex", sway=18.0, nod=6 * np.sin(2 * np.pi * f / 3.0))
        # Melman: behind, neck swaying, slowly turning
        q = c + 2.8 * v - 1.5 * t
        ops, _, _ = self._char(st, "/World/EasterEggs/Melman", "melman", lf)
        self._motion(ops, np.full(NF, q[0]), np.full(NF, q[1]), np.full(NF, self._z(*q) - 0.02),
                     face - 20 + 15 * np.sin(2 * np.pi * f / 7.0))
        self._anim(st, "/World/EasterEggs/Melman", "melman", sway=30.0, nod=8 * np.sin(2 * np.pi * f / 5.0), tail=20.0)
        # Gloria: dances beside Alex (hips sway, arms up in turn, little bounce, turning to the trail and back)
        if it.get("gloria", True):
            q = c - 0.6 * v + 2.0 * t
            ops, _, _ = self._char(st, "/World/EasterEggs/Gloria", "gloria", lf)
            self._motion(ops, np.full(NF, q[0]), np.full(NF, q[1]),
                         self._z(*q) - 0.02 + 0.06 * np.abs(np.sin(2 * np.pi * 1.0 * f)),
                         face - 15 + 35 * np.sin(2 * np.pi * f / 5.0), roll=5 * np.sin(2 * np.pi * 1.0 * f))
            self._anim(st, "/World/EasterEggs/Gloria", "gloria", sway=26.0, chest=40.0,
                       nod=8 * np.sin(2 * np.pi * 2.0 * f))
        # Marty: trots circles around them
        zc, r = c + 0.8 * v, 4.6
        ang = 2 * np.pi * f / LOOP_S
        x, y = zc[0] + r * np.cos(ang), zc[1] + r * np.sin(ang)
        ops, _, _ = self._char(st, "/World/EasterEggs/Marty", "marty", lf)
        self._motion(ops, x, y, self._ground(x, y, 0.02), np.degrees(ang) + 90.0)
        self._anim(st, "/World/EasterEggs/Marty", "marty", legs=(24.0, 1.7, np.ones(NF)), sway=10.0,
                   nod=6 * np.sin(2 * np.pi * f * 1.7), tail=30.0)

    # W3 -------------------------------------------------------------
    def _p_kong(self, it):
        h = float(it.get("height", 14.0))
        c, t, v = self._spot(it.get("route_frac", 0.55), it.get("offset", 22.0), 0.4 * h)
        self._clear(*c, 0.45 * h)
        self.blocks.append((float(c[0]), float(c[1]), 0.55 * h))
        pile = c - 0.36 * h * v + 0.16 * h * t      # his banana stash, on the trail side
        self._clear(*pile, 3.2)
        self.blocks.append((float(pile[0]), float(pile[1]), 3.0))
        self.plans.append((self._w_kong, it, dict(c=c, v=v, t=t, h=h, pile=pile)))
        self.placed.append(dict(kind="kong", xy=[float(c[0]), float(c[1])], z=self._z(*c), height=h, view=True))

    @staticmethod
    def kong_poses():
        """Key poses for the display, solved with full-skeleton IK (cached). Targets are fractions of the model's
        bounding box (x: right side > 0.5, y: up, z: forward). Feet stay planted on their rest positions."""
        cache = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "cache", "kong_poses_v1.npz")
        if os.path.exists(cache):
            z = np.load(cache)
            return {k: (z[k + "_R"], z[k + "_T"], z[k + "_S"]) for k in ("U", "Q", "BR", "BL", "T", "QU")}
        m = model("kong")
        ps = PoseSolver(m)
        F = ps.frac
        P0 = m.rest_skel[:, 3, :3]
        feet = {j: P0[j] for j in (3, 28, 5, 30)}
        legs, spine = [1, 2, 3, 26, 27, 28], [0, 52, 53, 54, 55, 56, 88, 89]
        armr, arml = [57, 58, 59, 60], [98, 99, 100, 101]

        def body(hips, chest, head, wr, wl):
            tg = {**feet, 0: F(hips), 55: F(chest), 89: F(head), 60: F(wr), 101: F(wl)}
            return ps.solve(m.base, tg, legs + spine + armr + arml, root_t=True, reg=0.03,
                            weights={3: 3, 28: 3, 5: 3, 30: 3})[0]

        def arms(pose, tr, tl, er=None, el=None):
            tg = {60: F(tr), 101: F(tl)}
            if er:
                tg[59] = F(er)
            if el:
                tg[100] = F(el)
            return ps.solve(pose, tg, armr + arml, reg=0.02)[0]
        P = {}
        P["U"] = body([0.5, 0.45, 0.45], [0.5, 0.77, 0.40], [0.5, 0.95, 0.62], [0.80, 0.48, 0.5], [0.20, 0.48, 0.5])
        P["Q"] = body([0.5, 0.40, 0.42], [0.5, 0.56, 0.78], [0.5, 0.62, 1.08], [0.78, 0.07, 1.0], [0.22, 0.07, 1.0])
        # cupped hand on the chest / other hand drawn back out in front, and the mirror
        P["BR"] = arms(P["U"], [0.57, 0.71, 0.95], [0.30, 0.76, 1.35], [0.80, 0.62, 0.6], [0.18, 0.66, 0.75])
        P["BL"] = arms(P["U"], [0.70, 0.76, 1.35], [0.43, 0.71, 0.95], [0.82, 0.66, 0.75], [0.20, 0.62, 0.6])
        P["T"] = arms(P["U"], [0.62, 1.25, 0.6], [0.38, 1.25, 0.6])
        P["QU"] = arms(P["Q"], [0.78, 0.62, 1.05], [0.22, 0.07, 1.0])
        os.makedirs(os.path.dirname(cache), exist_ok=True)
        np.savez(cache, **{f"{k}_{n}": a for k, v in P.items() for n, a in zip("RTS", v)})
        return P

    def _w_kong(self, st, it, s, lf):
        """Silverback display (Schaller 1963; Wright et al. 2021, Sci. Rep. 11:6879): from a knuckle-walking stance
        he hoots and rises onto his legs, flings his arms up (the vegetation toss), drums on his chest with cupped,
        alternating hands (~5 beats/s, bouts of ~2.5 s), drops back onto all fours and slaps the ground with one
        palm; then a second, shorter bout."""
        c, v, t, h = s["c"], s["v"], s["t"], s["h"]
        face = math.degrees(math.atan2(-v[1], -v[0]))
        f = np.arange(NF) / FPS
        P = self.kong_poses()
        keys = [(0.0, "Q"), (2.4, "Q"), (3.6, "U"), (4.0, "U"), (4.6, "T"), (5.0, "T"), (5.5, "B"), (8.3, "B"),
                (8.8, "U"), (9.8, "QU"), (10.3, "QU"), (10.55, "Q!"), (13.4, "Q"), (14.5, "U"), (14.9, "B"),
                (17.5, "B"), (18.1, "U"), (19.2, "Q"), (20.0, "Q")]
        kt = np.array([k[0] for k in keys])

        def pose_at(name, tt):
            if name.rstrip("!") == "B":
                w = 0.5 + 0.5 * math.sin(2 * math.pi * 2.5 * tt)       # 2.5 Hz per hand = 5 beats/s
                w = w * w * (3 - 2 * w)
                return mix_pose(P["BR"], P["BL"], w)
            return P[name.rstrip("!")]
        m = model("kong")
        rig = ProcRig(m, upright=True)
        Rs, Ts, Ss = [], [], []
        for tt in f:
            i = int(np.clip(np.searchsorted(kt, tt, side="right") - 1, 0, len(keys) - 2))
            t0, t1 = kt[i], kt[i + 1]
            u = float(np.clip((tt - t0) / max(t1 - t0, 1e-6), 0, 1))
            u = u * u if keys[i + 1][1].endswith("!") else u * u * (3 - 2 * u)   # slam accelerates into the ground
            R, T, S = mix_pose(pose_at(keys[i][1], tt), pose_at(keys[i + 1][1], tt), u)
            Rs.append(R)
            Ts.append(T)
            Ss.append(S)
        Rs, Ts, Ss = np.array(Rs), np.array(Ts), np.array(Ss)
        # looking around (neck/head yaw), stronger while on all fours
        quad = 1 - pulse(f, 3.0, 9.3, 0.8) - pulse(f, 14.0, 18.6, 0.8)
        look = np.radians(22) * np.sin(2 * np.pi * f / 5.0) * (0.35 + 0.65 * quad)
        for j, share in ((88, 0.5), (89, 0.5)):
            ax = rig._local_axis(j, [0, 1, 0])
            Rs[:, j] = qmul(Rs[:, j], qaxis(np.broadcast_to(ax, (NF, 3)), share * look))
        # breathing / heave
        for j in (53, 54):
            ax = rig._local_axis(j, [1, 0, 0])
            Rs[:, j] = qmul(Rs[:, j], qaxis(np.broadcast_to(ax, (NF, 3)), np.radians(1.5) * np.sin(2 * np.pi * f / 2.6)))
        ops, _, _ = self._char(st, "/World/EasterEggs/Kong", "kong", lf, h)
        slam = pulse(f, 10.5, 10.9, 0.15)
        z = np.full(NF, self._z(*c) - 0.15) - 0.015 * h * slam
        self._motion(ops, np.full(NF, c[0]), np.full(NF, c[1]), z, face + 10 * np.sin(2 * np.pi * f / 10.0))
        skel_rel = m.rel(m.skel)
        st.OverridePrim(f"/World/EasterEggs/Kong/Model/{skel_rel}")
        anim = write_anim(st, f"/World/EasterEggs/Kong/Model/{skel_rel.rsplit('/', 1)[0]}/EggAnim", m.joints, Rs, Ts, Ss)
        from pxr import UsdSkel
        UsdSkel.BindingAPI.Apply(st.GetPrimAtPath(f"/World/EasterEggs/Kong/Model/{skel_rel}")).CreateAnimationSourceRel(
        ).SetTargets([anim.GetPath()])
        self._banana_pile(st, s["pile"], face + 30, lf)

    def _banana_pile(self, st, c, yaw0, lf):
        """Seven giant bananas heaped up (bottom row of four, two on top, one crowning it) and a peeled one
        propped against the heap."""
        mb = model("banana")
        L = CHARS["banana"][1]
        sb = L / mb.size[0]
        thick = mb.size[2] * sb
        rng = np.random.default_rng(7)
        lay = [(0.0, 0.0, 0, 8), (0.15, 0.62, 0, -10), (-0.1, -0.62, 0, 22), (0.3, 1.2, 0, 4),
               (0.05, 0.3, 1, 16), (0.1, -0.32, 1, -14), (0.15, 0.0, 2, 38)]
        a = math.radians(yaw0)
        R2 = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        for i, (dx, dy, lvl, yw) in enumerate(lay):
            q = np.asarray(c) + R2 @ np.array([dx * L / 2.2, dy * L / 2.2])
            root = UsdGeom.Xform.Define(st, f"/World/EasterEggs/BananaPile/Banana_{i}")
            root.AddTranslateOp().Set(Gf.Vec3d(float(q[0]), float(q[1]), self._z(*q) - 0.04 + lvl * 0.78 * thick))
            root.AddRotateZOp().Set(float(yaw0 + yw + rng.uniform(-5, 5)))
            root.AddRotateXOp().Set(float(rng.uniform(-8, 8) if lvl else rng.uniform(-3, 3)))
            mdl = UsdGeom.Xform.Define(st, f"/World/EasterEggs/BananaPile/Banana_{i}/Model")
            mdl.AddScaleOp().Set(Gf.Vec3f(sb, sb, sb))
            mdl.AddTranslateOp().Set(Gf.Vec3d(-(mb.mn[0] + mb.mx[0]) / 2, -(mb.mn[1] + mb.mx[1]) / 2, -mb.mn[2]))
            mdl.GetPrim().GetReferences().AddReference(os.path.relpath(mb.path, os.path.dirname(lf)))
        q = np.asarray(c) + R2 @ np.array([-0.9, 0.35]) * L / 2.2
        ops, _, _ = self._char(st, "/World/EasterEggs/BananaPile/Peeled", "peeled_banana", lf)
        self._static(ops, q[0], q[1], self._z(*q) - 0.03, yaw0 + 200, roll=0.0, pitch=-14.0)

    # W4 -------------------------------------------------------------
    def _p_dinosaurs(self, it):
        c, t, v = self._spot(it.get("route_frac", 0.5), it.get("offset", 14.0), 6.0)
        A, B = c - 7.0 * t, c + 7.0 * t
        for a in np.linspace(0, 1, 8):
            self._clear(*(A + a * (B - A)), 4.0)
        c2, t2, v2 = self._spot(min(it.get("route_frac", 0.5) + 0.25, 0.9), it.get("offset", 14.0) + 6, 9.0)
        self._clear(*c2, 11.0)
        for a in np.linspace(0, 1, 8):
            q = A + a * (B - A)
            self.blocks.append((float(q[0]), float(q[1]), 5.0))
        self.blocks.append((float(c2[0]), float(c2[1]), 11.5))
        self.plans.append((self._w_dinos, it, dict(A=A, B=B, t=t, v=v, c2=c2, t2=t2, v2=v2)))
        self.placed.append(dict(kind="trex", xy=[float(c[0]), float(c[1])], z=self._z(*c), height=5.0, view=True))
        self.placed.append(dict(kind="brontosaurus", xy=[float(c2[0]), float(c2[1])], z=self._z(*c2), height=7.0,
                                view=True))
        if it.get("spinosaurus", True):
            self._p_spino(it)

    # spinosaurus loop, built from its own clips (Walk 5 s and Run 1.67 s are in-place cycles; Roar; Attack1)
    #   (t0, t1, clip, speed)  speed: "w" walk, "r" run, "wr"/"rw" ramps, 0 = standing/turning
    SPINO_SEG = [(0.0, 1.6, "Walk", "w"), (1.6, 2.1, "Run", "wr"), (2.1, 4.9, "Run", "r"), (4.9, 5.5, "Walk", "rw"),
                 (5.5, 9.6, "Roar", 0), (9.6, 11.4, "Walk", "turn"),
                 (11.4, 13.0, "Walk", "w"), (13.0, 13.5, "Run", "wr"), (13.5, 16.3, "Run", "r"), (16.3, 16.9, "Walk", "rw"),
                 (16.9, 18.4, "Attack1", 0), (18.4, 20.0, "Walk", "turn")]

    def _spino_profile(self):
        """Per-frame forward speed (m/s) and gait weights for the loop; speeds match the clips' foot speed at the
        13 m size (walk ~1.9 m/s, run ~7.8 m/s)."""
        m = model("spino")
        sc = CHARS["spino"][1] / m.size[1]
        vw, vr = 38.4 * sc, 148.0 * sc      # stance-foot speeds of the in-place Walk / Run clips (model units/s)
        f = np.arange(NF) / FPS
        v = np.zeros(NF)
        for t0, t1, clip, sp in self.SPINO_SEG:
            k = (f >= t0) & (f < t1)
            u = (f[k] - t0) / (t1 - t0)
            if sp == "w":
                v[k] = vw
            elif sp == "r":
                v[k] = vr
            elif sp == "wr":
                v[k] = vw + (vr - vw) * u
            elif sp == "rw":
                v[k] = vr + (vw - vr) * u
        return f, v, vw, vr

    def _p_spino(self, it):
        """Spinosaurus walks out, breaks into a RUN straight across the route (a fast moving obstacle for navigation
        tests), slows, roars, turns, and runs back across, snapping its jaws before turning again."""
        w = self.w
        f, v, _, _ = self._spino_profile()
        span = float(np.sum(v[f < 9.6]) / FPS)          # distance covered by one crossing
        half = span / 2
        r = np.asarray(max(w.route_paths, key=len), float)
        d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(r, axis=0), axis=1))]
        best = None
        for frac in (it.get("spino_frac", 0.8), 0.75, 0.85, 0.7, 0.9, 0.65):
            sc_ = frac * d[-1]
            c = np.array([np.interp(sc_, d, r[:, 0]), np.interp(sc_, d, r[:, 1])])
            tv = np.array([np.interp(sc_ + 5, d, r[:, 0]) - np.interp(sc_ - 5, d, r[:, 0]),
                           np.interp(sc_ + 5, d, r[:, 1]) - np.interp(sc_ - 5, d, r[:, 1])])
            tv /= np.linalg.norm(tv) + 1e-9
            n = np.array([-tv[1], tv[0]])
            pts = [c + a * n for a in np.linspace(-half - 5, half + 5, 17)]
            if all(self._ok(q, 3.0) or np.linalg.norm(q - c) < 4 for q in pts):
                best = (c, tv, n)
                break
        if best is None:
            best = (c, tv, n)
        c, tv, n = best
        A, B = c - half * n, c + half * n
        for a in np.linspace(-1.0, 1.0, 26):
            self._clear(*(c + a * (half + 6.0) * n), 3.8)
        # crossing times: when the root passes the centre (first leg A->B, second B->A)
        pos = np.cumsum(v) / FPS
        cross = [float(f[np.argmax(pos >= half)]), float(f[np.argmax(pos >= span + half)])]
        x, y, _ = self._spino_track(A, B, n)
        self.plans.append((self._w_spino, it, dict(A=A, B=B, n=n, c=c)))
        self.placed.append(dict(kind="spinosaurus", xy=[float(c[0]), float(c[1])], z=self._z(*c), height=5.3,
                                view=True, on_path=True, cross_t=cross, speed_run_ms=round(float(v.max()), 2),
                                track=[[float(t_), float(a_), float(b_)] for t_, a_, b_ in
                                       zip(f[::6], x[::6], y[::6])] + [[LOOP_S, float(x[0]), float(y[0])]]))

    def _spino_track(self, A, B, n):
        f, v, _, _ = self._spino_profile()
        hd = math.degrees(math.atan2(n[1], n[0]))
        pos = np.cumsum(v) / FPS
        span = float(np.linalg.norm(B - A))
        s_ = np.where(f < 9.6, np.minimum(pos, span), np.maximum(span - (pos - span), 0.0))
        x, y = A[0] + s_ * n[0], A[1] + s_ * n[1]
        yaw = np.full(NF, hd)
        for t0, t1, sp in ((9.6, 11.4, 0), (18.4, 20.0, 1)):
            k = (f >= t0) & (f < t1)
            u = smoothstep(0, 1, (f[k] - t0) / (t1 - t0))
            yaw[k] = hd + 180 * (u + sp)
        yaw[(f >= 11.4) & (f < 18.4)] = hd + 180
        return x, y, yaw

    def _w_spino(self, st, it, s, lf):
        A, B, n = s["A"], s["B"], s["n"]
        m = model("spino")
        f, v, vw, vr = self._spino_profile()
        x, y, yaw = self._spino_track(A, B, n)
        seg = self.SPINO_SEG
        Rs, Ts, Ss = [], [], []

        def seg_pose(i, tt):
            t0, t1, clip, sp = seg[i]
            if clip == "Roar":       # open (0.8-3.4 s of the clip), then the close (10.0-13.0 s) time-compressed
                u = tt - t0
                tau = 0.8 + u if u < 2.6 else 10.0 + (u - 2.6) * 2.0
                return m.clip_pose("Roar", tau)
            if clip == "Attack1":
                return m.clip_pose("Attack1", 0.3 + (tt - t0))
            if sp in ("wr", "rw"):
                u = (tt - t0) / (t1 - t0)
                wr = u if sp == "wr" else 1 - u
                wr = wr * wr * (3 - 2 * wr)
                from char_rig import mix_pose as mp
                return mp(m.clip_pose("Walk", tt), m.clip_pose("Run", tt), wr)
            return m.clip_pose(clip, tt)
        xf = 0.3
        for tt in f:
            i = max(k for k, sg in enumerate(seg) if sg[0] <= tt + 1e-9)
            P = seg_pose(i, tt)
            if i > 0 and tt - seg[i][0] < xf and seg[i - 1][2] != seg[i][2]:     # cross-fade from the previous clip
                P = mix_pose(seg_pose(i - 1, tt), P, smoothstep(0, xf, tt - seg[i][0]))
            Rs.append(P[0])
            Ts.append(P[1])
            Ss.append(P[2])
        ops, _, _ = self._char(st, "/World/EasterEggs/Spinosaurus", "spino", lf)
        self._motion(ops, x, y, self._ground(x, y, 0.05), yaw)
        self._bind(st, "/World/EasterEggs/Spinosaurus", m, np.array(Rs), np.array(Ts), np.array(Ss))

    def _bind(self, st, ppath, m, Rs, Ts, Ss):
        from pxr import UsdSkel
        skel_rel = m.rel(m.skel)
        st.OverridePrim(f"{ppath}/Model/{skel_rel}")
        anim = write_anim(st, f"{ppath}/Model/{skel_rel.rsplit('/', 1)[0]}/EggAnim", m.joints, Rs, Ts, Ss)
        UsdSkel.BindingAPI.Apply(st.GetPrimAtPath(f"{ppath}/Model/{skel_rel}")).CreateAnimationSourceRel().SetTargets(
            [anim.GetPath()])

    def _w_dinos(self, st, it, s, lf):
        A, B, t, v = s["A"], s["B"], s["t"], s["v"]
        f = np.arange(NF) / FPS
        hd = math.degrees(math.atan2(t[1], t[0]))
        face = math.degrees(math.atan2(-v[1], -v[0]))
        # T. rex: stalks A -> B, turns to the trail and roars, stalks back, roars again
        x, y, yaw = self._keys([(0, *A, hd), (7.0, *B, hd), (7.8, *B, face), (9.8, *B, face), (10.6, *B, hd + 180),
                                (17.6, *A, hd + 180), (18.4, *A, hd + 360), (20.0, *A, hd + 360)])
        walking = ((f < 7.0) | ((f > 10.6) & (f < 17.6))).astype(float)
        walking = _smooth(walking, 8)
        roar = pulse(f, 7.8, 9.8, 0.4)
        ops, _, _ = self._char(st, "/World/EasterEggs/TRex", "trex", lf)
        bob = 0.08 * np.abs(np.sin(2 * np.pi * 0.8 * f)) * walking
        self._motion(ops, x, y, self._ground(x, y, 0.05) + bob, yaw)
        self._anim(st, "/World/EasterEggs/TRex", "trex", legs=(26.0, 0.8, walking), sway=12.0, nod=-30.0 * roar,
                   tail=18.0)
        # Brontosaurus: browses in place, neck sweeping, slow steps while it turns
        c2, v2 = s["c2"], s["v2"]
        face2 = math.degrees(math.atan2(-v2[1], -v2[0])) + 60
        turn = 25 * np.sin(2 * np.pi * f / LOOP_S)
        ops, _, _ = self._char(st, "/World/EasterEggs/Brontosaurus", "bronto", lf)
        self._motion(ops, np.full(NF, c2[0]), np.full(NF, c2[1]), np.full(NF, self._z(*c2) - 0.1), face2 + turn)
        stepping = np.abs(np.cos(2 * np.pi * f / LOOP_S))
        self._anim(st, "/World/EasterEggs/Brontosaurus", "bronto", legs=(10.0, 0.5, stepping), sway=40.0,
                   nod=15 * np.sin(2 * np.pi * f / 6.0), tail=16.0)

    # W5 -------------------------------------------------------------
    def _p_delorean(self, it):
        d = getattr(self, "delorean", None)
        if d is None:
            return
        self._clear(*d["xy"], 4.5)
        self.blocks.append((float(d["xy"][0]), float(d["xy"][1]), 4.5))
        self.plans.append((self._w_delorean, it, d))
        self.placed.append(dict(kind="delorean", xy=[float(d["xy"][0]), float(d["xy"][1])], z=d["z"], height=1.4,
                                view=True))

    def _w_delorean(self, st, it, d, lf):
        ops, _, _ = self._char(st, "/World/EasterEggs/DeLorean", "delorean", lf)
        self._static(ops, d["xy"][0], d["xy"][1], d["z"], d["yaw"], roll=6.0, pitch=-8.0)

    # W6 -------------------------------------------------------------
    def _p_penguins_moose(self, it):
        w = self.w
        best = None
        for b in (bb for bb in w.water.bodies if bb["kind"] == "pond"):
            dd = self._path_dist(b["xy"])
            if best is None or dd < best[0]:
                best = (dd, b)
        if best and best[0] < 35:
            b = best[1]
            c = np.array(b["xy"], float)
            p, _ = self._path()
            k = int(np.argmin(np.linalg.norm(p - c[None], axis=1)))
            to = p[k] - c
            to /= np.linalg.norm(to) + 1e-9
            L = 0.55 * b["radius"]
        else:
            c, t, n = self._spot(it.get("route_frac", 0.6), 6.0, 3.0)
            to, L = -n, 3.0
        self.plans.append((self._w_penguins, it, dict(c=c, to=to, L=L)))
        self.blocks.append((float(c[0]), float(c[1]), L + 2.0))
        g = c + 0.45 * L * to          # the group's mean position (they march on the path side of the pond)
        self.placed.append(dict(kind="penguins", xy=[float(g[0]), float(g[1])], z=self._z(*g), height=0.8, view=True))
        q, t, v = self._spot(it.get("route_frac", 0.6) - 0.25, it.get("offset", 10.0), 4.0)
        A, B = q - 5.0 * t, q + 5.0 * t
        for lane in (0.0, 2.0 * self.MOOSE_R):            # out lane and the return lane beside it
            for a in np.linspace(0, 1, 6):
                q_ = A + a * (B - A) + lane * v
                self._clear(*q_, 2.2)
                self.blocks.append((float(q_[0]), float(q_[1]), 3.0))
        self.plans.append((self._w_moose, it, dict(A=A, B=B, t=t, v=v)))
        self.placed.append(dict(kind="moose", xy=[float(q[0]), float(q[1])], z=self._z(*q), height=2.3, view=True))
        if it.get("ice_age", True):
            self._p_ice_age(it)

    def _p_ice_age(self, it):
        """The herd from Ice Age: Manny and Ellie (mammoths) plod side by side along the trail, Diego (sabre-tooth)
        scouts ahead; they stop, Diego turns to the trail, Manny swings his trunk, then they head back."""
        c, t, v = self._spot(it.get("herd_frac", 0.33), it.get("herd_offset", 12.0), 6.0)
        A, B = c - 7.0 * t, c + 7.0 * t
        for a in np.linspace(0, 1, 8):
            for lane in (0.0, 4.0):
                q = A + a * (B - A) + lane * v
                self._clear(*q, 3.6)
                self.blocks.append((float(q[0]), float(q[1]), 4.5))
        self.plans.append((self._w_ice_age, it, dict(A=A, B=B, t=t, v=v)))
        self.placed.append(dict(kind="ice_age_herd", xy=[float(c[0]), float(c[1])], z=self._z(*c), height=4.3,
                                view=True))

    def _w_ice_age(self, st, it, s, lf):
        A, B, t, v = s["A"], s["B"], s["t"], s["v"]
        f = np.arange(NF) / FPS
        hd = math.degrees(math.atan2(t[1], t[0]))
        face = math.degrees(math.atan2(-v[1], -v[0]))
        walking = _smooth(((f < 8.0) | ((f > 12.0) & (f < 18.5))).astype(float), 10)
        for nm, lane, lead, look in (("manny", 0.0, 0.0, 0.0), ("ellie", 4.0, -1.5, 0.0), ("diego", -1.6, 5.0, 1.0)):
            a0, b0 = A + lane * v + lead * t, B + lane * v + lead * t
            keys = [(0, *a0, hd), (8.0, *b0, hd)]
            if look:   # Diego turns to stare at the trail
                keys += [(8.6, *b0, face), (10.6, *b0, face)]
            else:
                keys += [(10.6, *b0, hd)]
            keys += [(12.0, *b0, hd + 180), (18.5, *a0, hd + 180), (20.0, *a0, hd + 360)]
            x, y, yaw = self._keys(keys)
            ops, _, _ = self._char(st, f"/World/EasterEggs/{nm.capitalize()}", nm, lf)
            freq = 1.6 if nm == "diego" else 0.75
            self._motion(ops, x, y, self._ground(x, y, 0.04) + (0.04 if nm == "diego" else 0.06) *
                         np.abs(np.sin(2 * np.pi * freq * f)) * walking, yaw)
            self._anim(st, f"/World/EasterEggs/{nm.capitalize()}", nm, legs=(18.0 if nm != "diego" else 24.0, freq, walking),
                       sway=(26.0 if nm != "diego" else 12.0), nod=(8 * np.sin(2 * np.pi * f / 3.0)), tail=18.0)

    def _w_penguins(self, st, it, s, lf):
        c, to, L = s["c"], s["to"], s["L"]
        # march towards the spot the tour camera actually watches from (planned after the eggs were placed)
        stop = next((q for q in getattr(self.w, "tour_stops", []) if q["kind"] == "penguins"), None)
        if stop is not None:
            d_ = np.array(stop["xy"], float) - c
            if np.linalg.norm(d_) > 1.0:
                to = d_ / np.linalg.norm(d_)
        f = np.arange(NF) / FPS
        side = np.array([-to[1], to[0]])
        hd = math.degrees(math.atan2(to[1], to[0]))      # towards the tour path
        names = ["skipper", "kowalski", "private"]
        for i, nm in enumerate(names):
            P0 = c + 0.1 * L * to + (i - 1) * 0.9 * side
            P1 = c + 0.8 * L * to + (i - 1) * 0.9 * side
            ops, _, _ = self._char(st, f"/World/EasterEggs/{nm.capitalize()}", nm, lf)
            if nm == "private":   # belly-slides across the ice and back
                x, y, yaw = self._keys([(0, *P0, hd), (1.5, *P0, hd), (4.5, *P1, hd), (6.5, *P1, hd), (7.2, *P1, hd + 180),
                                        (9.0, *P1, hd + 180), (12.0, *P0, hd + 180), (14.0, *P0, hd + 180),
                                        (14.7, *P0, hd + 360), (20.0, *P0, hd + 360)])
                sl = ((f >= 1.5) & (f < 4.5)) | ((f >= 9.0) & (f < 12.0))
                pitch = _smooth(np.where(sl, 78.0, 0.0), 8)
                roll = np.where(sl, 0.0, 4 * np.sin(2 * np.pi * 2.0 * f))
                z = self._ground(x, y) + 0.2 * pitch / 78.0
            else:                 # march in step towards the path, salute (flap), march back
                off = 0.0 if nm == "skipper" else 0.8
                x, y, yaw = self._keys([(0, *P0, hd), (8.0, *P1, hd), (10.0, *P1, hd), (10.8, *P1, hd + 180),
                                        (18.8, *P0, hd + 180), (20.0, *P0, hd + 360)])
                pitch = np.zeros(NF)
                roll = 9 * np.sin(2 * np.pi * 2.3 * f + off)
                z = self._ground(x, y) + 0.03 * np.abs(np.sin(2 * np.pi * 2.3 * f + off))
            self._motion(ops, x, y, z, yaw, roll, pitch)
            self._anim(st, f"/World/EasterEggs/{nm.capitalize()}", nm, sway=14.0,
                       chest=30.0, nod=6 * np.sin(2 * np.pi * f / 3.0))

    # Moose (clips from the user's GLB). The walk clips carry root motion on RigRoot_01 (local +Z, cm); it is removed
    # from the pose and the prim is moved along a racetrack instead, with each clip's playback rate matched to the
    # ground speed so the hooves stay planted:
    #   stand & look -> WalkSlow out along the lane -> graze (Stand_Eating_01) -> WalkSlow U-turn
    #   -> Walk back on the parallel lane -> Walk U-turn into the start
    MOOSE_R = 1.1                                                   # U-turn radius (m)
    MOOSE_SEG = [(0.0, 1.0, "Stand_Breathing_01", 0), (1.0, 6.5, "WalkSlow", 1), (6.5, 12.0, "Stand_Eating_01", 0),
                 (12.0, 14.2, "WalkSlow", 2), (14.2, 18.6, "Walk", 3), (18.6, 20.0, "Walk", 4)]
    MOOSE_CLIP_SPEED = {"WalkSlow": 1.158, "Walk": 1.646}         # root-motion speed, model units / s

    def _w_moose(self, st, it, s, lf):
        A, B, t, v = s["A"], s["B"], s["t"], s["v"]
        m = model("moose")
        f = np.arange(NF) / FPS
        _, tgt, ax, _ = CHARS["moose"]
        sc = tgt / m.size[ax]
        r = self.MOOSE_R
        Ls = float(np.linalg.norm(B - A))
        seg = self.MOOSE_SEG
        # arclength targets at the end of each path leg (leg ids 1..4): out, U-turn, back, U-turn
        leg_end = {0: None, 1: Ls, 2: Ls + math.pi * r, 3: 2 * Ls + math.pi * r, 4: 2 * Ls + 2 * math.pi * r}
        svals = np.zeros(NF)
        cur = 0.0
        for t0, t1, clip, leg in seg:
            k = (f >= t0) & (f < t1 + 1e-9)
            if leg:
                u = (f[k] - t0) / (t1 - t0)
                svals[k] = cur + (leg_end[leg] - cur) * u
                cur = leg_end[leg]
            else:
                svals[k] = cur
        total = leg_end[4]

        def at(sv):          # racetrack point and heading (A->B out, U-turn on the +v side, back, U-turn)
            sv = sv % total
            if sv <= Ls:
                return A + sv * t, t
            sv -= Ls
            if sv <= math.pi * r:
                a = sv / r
                c = B + r * v
                return c - r * (math.cos(a) * v) + r * math.sin(a) * t, math.cos(a) * t + math.sin(a) * v
            sv -= math.pi * r
            if sv <= Ls:
                return B + 2 * r * v - sv * t, -t
            sv -= Ls
            a = sv / r
            c = A + r * v
            return c + r * math.cos(a) * v - r * math.sin(a) * t, -math.cos(a) * t - math.sin(a) * v

        pts = [at(sv) for sv in svals]
        x = np.array([p[0][0] for p in pts])
        y = np.array([p[0][1] for p in pts])
        hdg = np.unwrap(np.array([math.atan2(p[1][1], p[1][0]) for p in pts]))
        yaw = np.degrees(hdg)
        # clip clocks: playback rate = ground speed / (clip root speed * scale)
        speed = np.gradient(svals, 1.0 / FPS)
        j_root = [str(j).split("/")[-1] for j in m.joints].index("RigRoot_01")
        tau = {}
        Rs, Ts, Ss = [], [], []

        def seg_pose(i, tt, adv):
            t0, t1, clip, leg = seg[i]
            if clip in self.MOOSE_CLIP_SPEED:
                tau[i] = tau.get(i, 0.0) + adv * speed_now / (self.MOOSE_CLIP_SPEED[clip] * sc)
                P = m.clip_pose(clip, tau[i])
            else:
                P = m.clip_pose(clip, tt - t0 + (0.6 if clip == "Stand_Eating_01" else 0.0))
            T = P[1].copy()
            T[j_root] = 0.0                                              # strip root motion
            return P[0], T, P[2]

        xf = 0.35
        for fi, tt in enumerate(f):
            speed_now = float(speed[fi])
            i = max(k for k, sg in enumerate(seg) if sg[0] <= tt + 1e-9)
            P = seg_pose(i, tt, 1.0 / FPS)
            if i > 0 and tt - seg[i][0] < xf:
                P = mix_pose(seg_pose(i - 1, tt, 1.0 / FPS), P, smoothstep(0, xf, tt - seg[i][0]))
            Rs.append(P[0])
            Ts.append(P[1])
            Ss.append(P[2])
        ops, _, _ = self._char(st, "/World/EasterEggs/Moose", "moose", lf)
        self._motion(ops, x, y, self._ground(x, y, 0.03), yaw)
        self._bind(st, "/World/EasterEggs/Moose", m, np.array(Rs), np.array(Ts), np.array(Ss))

    # ------------------------------------------------------------------ write
    def write(self, out_dir):
        path = f"{out_dir}/easter_eggs.usdc"
        for old in (path, f"{out_dir}/easter_eggs.usda"):
            if os.path.exists(old):
                os.remove(old)
        if not self.enabled or not self.plans:
            return None
        st = Usd.Stage.CreateNew(path)
        UsdGeom.SetStageMetersPerUnit(st, 1.0)
        UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
        st.SetStartTimeCode(0)
        st.SetEndTimeCode(NF)
        st.SetTimeCodesPerSecond(FPS)
        st.SetFramesPerSecond(FPS)
        st.SetDefaultPrim(st.OverridePrim("/World"))
        UsdGeom.Scope.Define(st, "/World/EasterEggs")
        for fn, it, s in self.plans:
            fn(st, it, s, path)
        st.GetRootLayer().Save()
        return path
