"""Character models (user-supplied rigged USDZ in assets/packs/animals): measuring, procedural skeletal motion, baking.

Each model is Y-up (cm). `measure()` skins the mesh at its rest animation to get the true size and the rest
skeleton (joint positions in model space). `ProcRig` classifies joints by where they sit in the body (legs, spine,
neck/head, tail, arms) and bakes a looping UsdSkel animation: the model's own clip if it has one (alligator,
moose idles), plus procedural layers - leg swing while walking, head/neck sway, head lift ("roar"), tail swish,
lowering T-posed arms, alternating arm raises (chest beat).
"""
import math
import os

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdSkel, Vt

import sys  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from paths import ANIMALS as ANIMAL_DIR  # noqa: E402


def _q(a):  # Gf.Quat -> np (w, x, y, z)
    return np.array([a.GetReal(), *a.GetImaginary()], float)


def qmul(a, b):
    w1, x1, y1, z1 = np.moveaxis(a, -1, 0)
    w2, x2, y2, z2 = np.moveaxis(b, -1, 0)
    return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], -1)


def qaxis(axis, ang):
    axis = np.asarray(axis, float)
    axis = axis / (np.linalg.norm(axis, axis=-1, keepdims=True) + 1e-12)
    h = np.asarray(ang)[..., None] / 2
    return np.concatenate([np.cos(h), np.sin(h) * axis], -1)


class Model:
    def __init__(self, file, clip=None):
        self.path = file if os.path.isabs(file) else f"{ANIMAL_DIR}/{file}"
        st = Usd.Stage.Open(self.path)
        self.stage = st
        self.mpu = UsdGeom.GetStageMetersPerUnit(st)
        root = st.GetDefaultPrim()
        self.root_path = root.GetPath()
        self.anim = None
        self.skel = None
        self.clips = {}                      # all SkelAnimations by prim name (multi-clip models, e.g. converted GLB)
        for p in st.Traverse():
            if p.IsA(UsdSkel.Animation):
                self.clips[p.GetName()] = p
                if self.anim is None:
                    self.anim = p
            if p.IsA(UsdSkel.Skeleton) and self.skel is None:
                self.skel = p
        if clip and clip in self.clips:
            self.anim = self.clips[clip]
        self._measure()

    def clip_pose(self, name, t):
        """(R, T, S) of clip `name` at t seconds (looped over the clip length, interpolated by USD)."""
        a = UsdSkel.Animation(self.clips[name])
        ts = a.GetRotationsAttr().GetTimeSamples()
        tc = self.stage.GetTimeCodesPerSecond()
        dur = (ts[-1] - ts[0]) / tc if len(ts) > 1 else 0.0
        tt = ts[0] + ((t % dur) if dur > 0 else 0.0) * tc
        R = np.array([_q(q) for q in a.GetRotationsAttr().Get(tt)])
        T = np.array(a.GetTranslationsAttr().Get(tt), float)
        sc = a.GetScalesAttr().Get(tt)
        S = np.array(sc, float) if sc is not None and len(sc) else np.ones_like(T)
        return R, T, S

    def clip_len(self, name):
        ts = UsdSkel.Animation(self.clips[name]).GetRotationsAttr().GetTimeSamples()
        return (ts[-1] - ts[0]) / self.stage.GetTimeCodesPerSecond() if len(ts) > 1 else 0.0

    def rel(self, prim):
        return str(prim.GetPath()).replace(str(self.root_path), "", 1).lstrip("/")

    def _measure(self):
        st = self.stage
        # the referencing prim's own xformOps replace the default prim's, so measure relative to the default prim
        root = st.GetDefaultPrim()
        self.root_inv = np.linalg.inv(np.array(UsdGeom.Xformable(root).ComputeLocalToWorldTransform(0))) \
            if root.IsA(UsdGeom.Xformable) else np.eye(4)
        cache = UsdSkel.Cache()
        pts = []
        for p in st.Traverse():
            if not p.IsA(UsdSkel.Root):
                continue
            cache.Populate(UsdSkel.Root(p), Usd.TraverseInstanceProxies())
            for b in cache.ComputeSkelBindings(UsdSkel.Root(p), Usd.TraverseInstanceProxies()):
                sq = cache.GetSkelQuery(b.GetSkeleton())
                xf = sq.ComputeSkinningTransforms(0)
                M = np.array(UsdGeom.Xformable(b.GetSkeleton().GetPrim()).ComputeLocalToWorldTransform(0)) @ self.root_inv
                for tq in b.GetSkinningTargets():
                    P = UsdGeom.Mesh(tq.GetPrim()).GetPointsAttr().Get()
                    if P is None:
                        continue
                    P = Vt.Vec3fArray(P)
                    tq.ComputeSkinnedPoints(xf, P, 0)
                    pts.append((np.c_[np.array(P), np.ones(len(P))] @ M)[:, :3])
        if not pts:
            for p in st.Traverse():
                if p.IsA(UsdGeom.Mesh):
                    P = np.array(UsdGeom.Mesh(p).GetPointsAttr().Get())
                    M = np.array(UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0)) @ self.root_inv
                    pts.append((np.c_[P, np.ones(len(P))] @ M)[:, :3])
        A = np.vstack(pts)
        self.rest_pts = A[:: max(1, len(A) // 20000)]
        self.mn, self.mx = A.min(0), A.max(0)
        self.size = self.mx - self.mn          # model units, model space (Y up, Z forward)
        if self.skel is None:
            return
        sk = UsdSkel.Skeleton(self.skel)
        self.skel_M = np.array(UsdGeom.Xformable(self.skel).ComputeLocalToWorldTransform(0)) @ self.root_inv
        self.joints = list(sk.GetJointsAttr().Get())
        self.topo = UsdSkel.Topology(Vt.TokenArray(self.joints))
        self.parents = np.array(self.topo.GetParentIndices())
        a = UsdSkel.Animation(self.anim) if self.anim else None
        rest = sk.GetRestTransformsAttr().Get()
        if a is not None and list(a.GetJointsAttr().Get() or []) == self.joints:
            self.anim_joints_match = True
        else:
            self.anim_joints_match = False
        self.rest_local = np.array([np.array(m) for m in rest])
        # rest pose from the animation at t0 (what renders) when it covers the skeleton
        if a is not None and self.anim_joints_match:
            self.clip_times = list(a.GetRotationsAttr().GetTimeSamples()) or [0.0]
            self.clip_tcps = self.stage.GetTimeCodesPerSecond()
            R, T, S = self.sample_clip(self.clip_times[0])
            self.base = (R, T, S)
        else:
            self.clip_times = [0.0]
            self.clip_tcps = 24.0
            R, T, S = [], [], []
            for m in rest:
                m = Gf.Matrix4d(m)
                t = m.ExtractTranslation()
                r = m.RemoveScaleShear().ExtractRotationQuat()
                R.append([r.GetReal(), *r.GetImaginary()])
                T.append(list(t))
                S.append([1, 1, 1])
            self.base = (np.array(R), np.array(T), np.array(S))
        self.rest_skel = self.fk(*self.base)

    def sample_clip(self, t):
        a = UsdSkel.Animation(self.anim)
        R = np.array([_q(q) for q in a.GetRotationsAttr().Get(t)])
        T = np.array(a.GetTranslationsAttr().Get(t), float)
        S = np.array(a.GetScalesAttr().Get(t), float)
        return R, T, S

    def has_clip(self):
        return self.anim is not None and self.anim_joints_match and len(self.clip_times) > 2

    def fk(self, R, T, S):
        """Joint transforms in model space (4x4, row-vector convention like Gf)."""
        n = len(R)
        out = np.zeros((n, 4, 4))
        for j in range(n):
            w, x, y, z = R[j]
            Rm = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)],
                           [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)],
                           [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]])
            L = np.eye(4)
            L[:3, :3] = Rm * np.asarray(S[j])[:, None]
            L[3, :3] = T[j]
            p = self.parents[j]
            out[j] = L @ (out[p] if p >= 0 else self.skel_M)
        return out


class ProcRig:
    """Joint classes from rest positions (u: tail 0 -> head 1 along +Z, h: height 0..1, s: side)."""

    def __init__(self, m: Model, upright=False):
        self.m = m
        P = m.rest_skel[:, 3, :3]
        self.P = P
        mn, mx = m.mn, m.mx
        L, H, W = max(mx[2] - mn[2], 1e-6), max(mx[1] - mn[1], 1e-6), max(mx[0] - mn[0], 1e-6)
        self.u = (P[:, 2] - mn[2]) / L
        self.h = (P[:, 1] - mn[1]) / H
        cx = 0.5 * (mn[0] + mx[0])
        self.s = (P[:, 0] - cx) / W
        self.upright = upright
        ch = [[] for _ in range(len(P))]
        for j, p in enumerate(m.parents):
            if p >= 0:
                ch[p].append(j)
        self.children = ch
        cen = np.abs(self.s) < 0.12
        if upright:   # bipeds: legs below the hips, arms high and out to the side
            self.legs = (self.h < 0.45) & (np.abs(self.s) > 0.04)
            self.arms = (self.h > 0.45) & (np.abs(self.s) > 0.14)
            self.head = cen & (self.h > 0.78)
            self.spine = cen & (self.h > 0.45) & (self.h <= 0.78)
            self.tail = np.zeros(len(P), bool)
        else:         # quadrupeds / reptiles / dinosaurs: Z is the body axis
            self.legs = (self.h < 0.42) & (np.abs(self.s) > 0.08) & (self.u > 0.15) & (self.u < 0.9)
            self.arms = np.zeros(len(P), bool)
            self.head = cen & (self.u > 0.72)
            self.tail = cen & (self.u < 0.32)
            self.spine = cen & ~self.head & ~self.tail
        # top joint of each arm chain (parent is not an arm joint)
        self.arm_roots = [j for j in np.nonzero(self.arms)[0] if m.parents[j] < 0 or not self.arms[m.parents[j]]]
        self.leg_roots = [j for j in np.nonzero(self.legs)[0] if m.parents[j] < 0 or not self.legs[m.parents[j]]]

    def _local_axis(self, j, axis_model, Rj=None):
        """Express a model-space axis in joint j's parent-relative rotation frame (so qmul(R, dq) turns about it)."""
        M = self.m.rest_skel[j][:3, :3]
        Mn = M / (np.linalg.norm(M, axis=1, keepdims=True) + 1e-12)
        return Mn @ np.asarray(axis_model, float)

    def arms_down_angles(self):
        """Angle about the body's forward axis that hangs each T-posed arm down (searched with FK)."""
        out = {}
        R0, T0, S0 = self.m.base
        for j in self.arm_roots:
            desc = self._desc(j)
            best = (1e9, 0.0)
            for a in np.radians(np.arange(-85, 86, 5)):
                R = R0.copy()
                R[j] = qmul(R0[j], qaxis(self._local_axis(j, [0, 0, 1]), a))
                F = self.m.fk(R, T0, S0)
                y = F[desc, 3, 1].mean() if desc else F[j, 3, 1]
                xs = np.abs(F[desc, 3, 0] - 0.5 * (self.m.mn[0] + self.m.mx[0])).mean() if desc else 0
                cost = y + 0.3 * -xs   # low, but keep the hands a little out from the body
                if cost < best[0]:
                    best = (cost, a)
            out[j] = best[1] * 0.85
        return out

    def _desc(self, j):
        out, st = [], list(self.children[j])
        while st:
            k = st.pop()
            out.append(k)
            st += self.children[k]
        return out

    def bake(self, nf, fps, base_frames=None, legs=None, sway=0.0, nod=None, tail=0.0, arms_down=False,
             chest=None, extra_lift=None):
        """Per-frame (R, T, S). legs/nod/chest/extra_lift: per-frame arrays (amplitudes in degrees, 0 = off)."""
        m = self.m
        f = np.arange(nf)
        t = f / fps
        R0, T0, S0 = m.base
        Rs = np.repeat(R0[None], nf, 0)
        Ts = np.repeat(T0[None], nf, 0)
        Ss = np.repeat(S0[None], nf, 0)
        if base_frames is not None:              # the model's own clip, looped
            for i in range(nf):
                Rs[i], Ts[i], Ss[i] = base_frames(t[i])
        X, Y, Z = [1, 0, 0], [0, 1, 0], [0, 0, 1]

        def rot(mask_or_idx, axis, ang):        # ang: (nf,) radians, applied in joint-local frame
            idx = np.nonzero(mask_or_idx)[0] if np.asarray(mask_or_idx).dtype == bool else mask_or_idx
            for j in idx:
                ax = self._local_axis(j, axis)
                Rs[:, j] = qmul(Rs[:, j], qaxis(np.broadcast_to(ax, (nf, 3)), ang[:, None][:, 0] if np.ndim(ang) == 1 else ang))

        if arms_down and self.arm_roots:
            for j, a in self.arms_down_angles().items():
                rot([j], Z, np.full(nf, a))
        if legs is not None and legs[0]:
            for j in self.leg_roots:
                ph = (0.0 if self.s[j] > 0 else math.pi) + (math.pi if (not self.upright and self.u[j] < 0.5) else 0.0)
                rot([j], X, np.radians(legs[0]) * np.sin(2 * np.pi * legs[1] * t + ph) * legs[2])
        if sway:
            nh = max(int(self.head.sum()), 1)
            rot(self.head, Y, np.radians(sway / nh) * np.sin(2 * np.pi * t / 4.0))
            ns = max(int(self.spine.sum()), 1)
            rot(self.spine, Y, np.radians(0.4 * sway / ns) * np.sin(2 * np.pi * t / 4.0 + 0.8))
        if nod is not None:
            nh = max(int(self.head.sum()), 1)
            rot(self.head, X, -np.radians(nod) / nh)
        if tail:
            nt = max(int(self.tail.sum()), 1)
            ph = (1 - self.u) * 3.0
            for j in np.nonzero(self.tail)[0]:
                rot([j], Y, np.radians(tail / nt * 2) * np.sin(2 * np.pi * t / 2.5 - ph[j]))
        if chest is not None and self.arm_roots:
            for k, j in enumerate(self.arm_roots):
                side = 1.0 if self.s[j] > 0 else -1.0
                beat = np.clip(np.sin(2 * np.pi * 2.2 * t + (0 if side > 0 else math.pi)), 0, None)
                rot([j], X, -np.radians(chest) * beat)
        return Rs, Ts, Ss


def write_anim(st, path, joints, Rs, Ts, Ss):
    anim = UsdSkel.Animation.Define(st, path)
    anim.CreateJointsAttr(Vt.TokenArray(joints))
    ra, ta, sa = anim.CreateRotationsAttr(), anim.CreateTranslationsAttr(), anim.CreateScalesAttr()
    nf = len(Rs)
    for f in range(nf + 1):
        k = f % nf
        ra.Set(Vt.QuatfArray([Gf.Quatf(*map(float, q)) for q in Rs[k]]), f)
        ta.Set(Vt.Vec3fArray.FromNumpy(Ts[k].astype(np.float32)), f)
        sa.Set(Vt.Vec3hArray([Gf.Vec3h(*map(float, v)) for v in Ss[k]]), f)
    return anim


# ------------------------------------------------------------------------------------------------ pose solving (IK)
def _rv_quat(rv):
    a = np.linalg.norm(rv)
    if a < 1e-12:
        return np.array([1.0, 0, 0, 0])
    return qaxis(rv / a, a)


def slerp(q0, q1, w):
    """Per-joint quaternion slerp (arrays (J,4)), w scalar."""
    d = np.sum(q0 * q1, -1, keepdims=True)
    q1 = np.where(d < 0, -q1, q1)
    d = np.abs(d).clip(-1, 1)
    th = np.arccos(d)
    s = np.sin(th)
    small = s < 1e-6
    a = np.where(small, 1 - w, np.sin((1 - w) * th) / np.where(small, 1, s))
    b = np.where(small, w, np.sin(w * th) / np.where(small, 1, s))
    q = a * q0 + b * q1
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def mix_pose(pa, pb, w):
    return (slerp(pa[0], pb[0], w), (1 - w) * pa[1] + w * pb[1], pa[2])


class PoseSolver:
    """Least-squares IK on the full skeleton: per-joint local rotation offsets (rotation vectors) and an optional
    root translation offset are solved so chosen joints reach model-space targets, with a pull back to the start
    pose. Targets are given as fractions of the model's skinned bounding box (0..1 per axis; Y up, Z forward)."""

    def __init__(self, m: Model):
        self.m = m

    def frac(self, f):
        return self.m.mn + np.asarray(f, float) * self.m.size

    def pos(self, pose, j):
        return self.m.fk(*pose)[j, 3, :3]

    def solve(self, pose, targets, free, root_t=False, reg=0.02, weights=None, iters=60):
        from scipy.optimize import least_squares
        R0, T0, S0 = pose
        free = list(free)
        H = float(self.m.size[1])
        tj = list(targets.keys())
        tp = np.array([targets[j] for j in tj], float)
        w = np.array([(weights or {}).get(j, 1.0) for j in tj])[:, None]
        tscale = max(np.linalg.norm(T0[0]), 1e-6)
        nfree = 3 * len(free)

        def build(x):
            R = R0.copy()
            for k, j in enumerate(free):
                R[j] = qmul(R0[j], _rv_quat(x[3 * k:3 * k + 3]))
            T = T0.copy()
            if root_t:
                T[0] = T0[0] + x[nfree:nfree + 3] * tscale
            return R, T, S0

        def res(x):
            R, T, S = build(x)
            P = self.m.fk(R, T, S)[tj, 3, :3]
            return np.r_[((P - tp) / H * w).ravel(), reg * x]

        x0 = np.zeros(nfree + (3 if root_t else 0))
        r = least_squares(res, x0, max_nfev=iters * len(x0), x_scale=1.0, diff_step=1e-3)
        out = build(r.x)
        err = np.linalg.norm((self.m.fk(*out)[tj, 3, :3] - tp) / H, axis=1)
        return out, err
