"""Render a camera tour video of a world (RTX, headless) -> worlds/<name>/previews/world<N>_tour.mp4

Run: ~/isaacsim/python.sh tools/render_tour.py worlds/<name> [--fps 30] [--width 1280 --height 720] [--speed 1.0]

Camera: a single continuous centripetal Catmull-Rom spline (eye + look-at), constant-speed arc-length
traversal with eased speed changes, low-pass filtered view direction and terrain-smoothed heights.
Shots (all derived from nav/metadata.json + heightmap, so it works for every world):
  1. quick aerial half-orbit                 2. descent onto the spawn region
  3. eye-level drive (1.7 m) along the generator's clearance-planned tour path (looks at easter eggs)
  4. crane shot sweeping round the biggest character   5. climb to a high overview
Moving characters (W4 spinosaurus) are tracked per frame; the animation clock is offset so it crosses ahead of the camera.
The timeline plays while rendering, so animated content (cloud shadows) moves and dynamic bodies are simulated.
"""
import argparse
import json
import math
import os
import shutil
import subprocess

ap = argparse.ArgumentParser()
ap.add_argument("world")
ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--width", type=int, default=1280)
ap.add_argument("--height", type=int, default=720)
ap.add_argument("--speed", type=float, default=1.0, help=">1 = shorter video")
ap.add_argument("--subframes", type=int, default=2)
ap.add_argument("--plan-only", action="store_true", help="compute the camera path, save a top-down plot, exit")
args = ap.parse_args()

if not args.plan_only:
    from isaacsim import SimulationApp  # noqa: E402
    app = SimulationApp({"headless": True, "width": args.width, "height": args.height, "renderer": "RayTracedLighting"})

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402
if not args.plan_only:
    import carb  # noqa: E402
    import omni.replicator.core as rep  # noqa: E402
    import omni.timeline  # noqa: E402
    import omni.usd  # noqa: E402
    from pxr import Gf, UsdGeom  # noqa: E402

wdir = os.path.abspath(args.world)
name = os.path.basename(wdir)
meta = json.load(open(f"{wdir}/nav/metadata.json"))
H = np.load(f"{wdir}/nav/heightmap.npy")
half = meta["size_m"] / 2
res = meta["terrain"]["res_m"]


def hz(x, y):
    i = int(np.clip(round((x + half) / res), 0, H.shape[1] - 1))
    j = int(np.clip(round((y + half) / res), 0, H.shape[0] - 1))
    return float(H[j, i])


def smooth_path(p, step=1.0, win=9):
    p = np.asarray(p, float)
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    s = np.arange(0, d[-1], step)
    q = np.c_[np.interp(s, d, p[:, 0]), np.interp(s, d, p[:, 1])]
    k = np.ones(win) / win
    if len(q) > win:
        q = np.c_[np.convolve(np.pad(q[:, 0], win // 2, mode="edge"), k, "valid"),
                  np.convolve(np.pad(q[:, 1], win // 2, mode="edge"), k, "valid")]
    return q


# ---------------------------------------------------------------- camera path: one continuous centripetal Catmull-Rom
# Control points (eye, look-at target, speed m/s) are laid out per shot; the eye and target curves are centripetal
# Catmull-Rom splines (alpha = 0.5: no cusps / self-intersections), sampled densely, re-parameterised by arc length
# and traversed at a smoothly varying speed with ease-in/out. The view direction is additionally low-pass filtered
# (zero-phase Gaussian) so the camera never snaps. Heights follow a Gaussian-smoothed terrain (no bobbing).
from scipy import ndimage  # noqa: E402

Hs = ndimage.gaussian_filter(H, 2.5 / res)        # ~2.5 m smoothing for eye heights
Hmax = ndimage.maximum_filter(Hs, int(6 / res))   # local high ground, for safe fly-over altitude


def hs(x, y, field=Hs):
    fx = np.clip((x + half) / res, 0, field.shape[1] - 1.001)
    fy = np.clip((y + half) / res, 0, field.shape[0] - 1.001)
    return float(ndimage.map_coordinates(field, [[fy], [fx]], order=1)[0])


def resample(path, step):
    p = np.asarray(path, float)
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    s = np.linspace(0, d[-1], max(2, int(d[-1] / step) + 1))
    return np.c_[np.interp(s, d, p[:, 0]), np.interp(s, d, p[:, 1])]


def catmull_rom(P, samples=40, alpha=0.5):
    """Centripetal Catmull-Rom through all points P (n x 3). Returns dense points and the segment index of each."""
    P = np.asarray(P, float)
    P = np.vstack([2 * P[0] - P[1], P, 2 * P[-1] - P[-2]])  # reflected end points
    out, seg = [], []
    for i in range(1, len(P) - 2):
        p0, p1, p2, p3 = P[i - 1], P[i], P[i + 1], P[i + 2]
        t0 = 0.0
        t1 = t0 + max(np.linalg.norm(p1 - p0), 1e-4) ** alpha
        t2 = t1 + max(np.linalg.norm(p2 - p1), 1e-4) ** alpha
        t3 = t2 + max(np.linalg.norm(p3 - p2), 1e-4) ** alpha
        for t in np.linspace(t1, t2, samples, endpoint=False):
            a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1
            a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
            a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
            b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2
            b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3
            out.append((t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2)
            seg.append(i - 1 + (t - t1) / (t2 - t1))
    out.append(P[-2])
    seg.append(len(P) - 3)
    return np.array(out), np.array(seg)


K = []  # (eye xyz, target xyz, speed m/s)
sx, sy = meta["spawn"]["xy"]
c = np.array([0.0, 0.0, hs(0, 0)])
routes = sorted(meta["route_check"], key=lambda r: -r["path_len_m"])
# canopy tops (1 m grid): aerial shots keep >= 3 m above any crown they pass over
_ct = f"{wdir}/nav/canopy_top.npy"
CT = ndimage.maximum_filter(np.load(_ct), 15) if os.path.exists(_ct) else None


def above_canopy(x, y, margin=5.0):
    if CT is None:
        return -1e9
    i = int(np.clip(round(x + half), 0, CT.shape[1] - 1))
    j = int(np.clip(round(y + half), 0, CT.shape[0] - 1))
    return float(CT[j, i]) + margin


# drive line: the generator's clearance-planned tour path, which detours past a viewpoint for every character
tp = meta.get("tour_path") or routes[0]["path"]
drive = resample(tp, 3.0)
# the crane rises straight up from the end of the drive: end the drive where the sky above is open
# (no crown within ~6 m), so the camera never climbs through a tree that stands over the goal
if os.path.exists(_ct):
    _ct_raw = np.load(_ct)
    # never cut the drive before it has passed the last character stop (+ 9 m)
    _stops = [np.array(st["xy"]) for st in meta.get("tour_stops", [])]
    k_min = max([int(np.argmin(np.linalg.norm(np.asarray(drive) - st_, axis=1))) for st_ in _stops], default=0) + 3
    k_min = min(max(k_min, 1), len(drive) - 1)
    for _rad in (13, 7, 3, 1):       # widest gap in the crowns first (cells = metres)
        _open = ndimage.maximum_filter(_ct_raw, _rad)

        def sky_open(q):
            i = int(np.clip(round(q[0] + half), 0, _open.shape[1] - 1))
            j = int(np.clip(round(q[1] + half), 0, _open.shape[0] - 1))
            return _open[j, i] < hs(*q) + 2.0

        k_open = next((k for k in range(len(drive) - 1, max(len(drive) - 16, k_min), -1) if sky_open(drive[k])), None)
        if k_open is not None:
            break
    if k_open is not None and k_open < len(drive) - 1:
        print(f"[tour] drive ends {3.0 * (len(drive) - 1 - k_open):.0f} m early, in a {_rad} m gap in the crowns",
              flush=True)
        drive = drive[:k_open + 1]
    elif k_open is None:
        print("[tour] no gap in the crowns near the goal; the crane rises from the goal", flush=True)
EYE = 1.7
eggs = meta.get("easter_eggs", [])
static_eggs = [e for e in eggs if not e.get("track")]
movers = [e for e in eggs if e.get("track")]
# 1. quick aerial half-orbit, ending above the spawn side
a_sp = math.atan2(drive[0][1], drive[0][0])
R, Hh = 1.3 * half, 0.5 * half
for a in np.linspace(a_sp + 1.0 * math.pi, a_sp, 6):
    K.append((np.array([R * math.cos(a), R * math.sin(a), c[2] + Hh]), c.copy(), 34.0))
# 2. straight descent onto the (clear) spawn pad, looking down the tour path
la = drive[min(6, len(drive) - 1)]
K.append((np.array([sx, sy, hs(sx, sy) + 22.0]), np.array([la[0], la[1], hs(*la)]), 10.0))
K.append((np.array([drive[0][0], drive[0][1], hs(*drive[0]) + 6.0]), np.array([la[0], la[1], hs(*la) + 1.0]), 5.0))


def sstep(a, b, x):
    t_ = min(max((x - a) / (b - a), 0.0), 1.0)
    return t_ * t_ * (3 - 2 * t_)


# 3. eye-level drive; slows down and turns to the characters it passes
for k, p in enumerate(drive):
    q = drive[min(k + 3, len(drive) - 1)] if k + 3 < len(drive) else p + (p - drive[k - 1]) * 3
    tgt = np.array([q[0], q[1], hs(*q) + EYE - 0.2])
    v = 4.0
    fwd_ = (q - p) / (np.linalg.norm(q - p) + 1e-9)
    for e in static_eggs:
        de = np.array(e["xy"]) - p
        dist = float(np.linalg.norm(de))
        reach = 22.0 + 1.5 * e["height"]
        if dist < reach and float(np.dot(de, fwd_)) > -4.0:
            wgt = 0.85 * (1 - sstep(0.4 * reach, reach, dist))
            if e["height"] < 1.6:   # small characters: lock the view on them and pass slowly (they get a zoom)
                wgt = min(1.0, 1.15 * wgt)
            et = np.array([*e["xy"], e["z"] + 0.45 * e["height"]])
            tgt = (1 - wgt) * tgt + wgt * et
            v = min(v, 4.0 - (2.9 if e["height"] < 1.6 else 2.3) * wgt)
    for e in movers:   # slow down around the crossing too (the look is handled per frame below)
        dist = float(np.linalg.norm(np.array(e["xy"]) - p))
        v = min(v, 4.0 - 1.8 * (1 - sstep(10.0, 30.0, dist)))
    K.append((np.array([p[0], p[1], hs(*p) + EYE]), tgt, v))
drive_end_k = len(K)
# 4. crane: rise out of the drive, sweep round the most imposing character, then climb to the overview
e_last = K[-1][0]
hero = max(static_eggs, key=lambda e: e["height"]) if static_eggs else None
if hero is not None:
    hx, hy = hero["xy"]
    hh = hero["height"]
    ht = np.array([hx, hy, hero["z"] + 0.5 * hh])
    Rr = max(1.9 * hh + 8.0, 14.0)
    stop = next((s_ for s_ in meta.get("tour_stops", []) if s_["kind"] == hero["kind"]), None)
    a0 = math.atan2((stop["xy"][1] if stop else e_last[1]) - hy, (stop["xy"][0] if stop else e_last[0]) - hx)
    zc = hero["z"] + max(0.8 * hh + 4.0, 8.0)
    up = np.array([e_last[0], e_last[1], max(hs(*e_last[:2], Hmax) + 14.0, above_canopy(*e_last[:2]))])
    K.append((up, ht, 7.0))
    for i, a in enumerate(np.linspace(a0 - 1.3, a0 + 1.3, 9)):
        x, y = hx + Rr * math.cos(a), hy + Rr * math.sin(a)
        z = max(zc - 0.35 * hh * math.sin(math.pi * i / 8), hs(x, y) + 4.0, above_canopy(x, y))
        K.append((np.array([x, y, z]), ht, 6.0))
    last = K[-1][0]
    K.append((np.array([last[0], last[1], max(last[2] + 12.0, above_canopy(*last[:2], 6.0))]), ht, 8.0))
else:
    K.append((np.array([e_last[0], e_last[1], max(hs(*e_last[:2], Hmax) + 25.0, above_canopy(*e_last[:2]))]),
              c.copy(), 7.0))
# 5. climb to a high overview and hold
e_hi = np.array([-0.2 * half, -1.15 * half, c[2] + 0.9 * half])
K.append((0.5 * (K[-1][0] + e_hi) + np.array([0, 0, 0.15 * half]), 0.5 * (K[-1][1] + c), 12.0))
K.append((e_hi, c.copy(), 6.0))

E, segE = catmull_rom([k[0] for k in K])
T, _ = catmull_rom([k[1] for k in K])
spd_ctrl = np.array([k[2] for k in K])
# soft floor: eye stays >= 1.5 m above the smoothed ground
for i in range(len(E)):
    g = hs(E[i, 0], E[i, 1]) + 1.5
    E[i, 2] = g + np.logaddexp(0, (E[i, 2] - g) * 8) / 8
# after the drive, never dip into the canopy (spline overshoot between crane / overview control points)
k_end = np.searchsorted(segE, drive_end_k - 0.5)
for i in range(k_end, len(E)):
    E[i, 2] = max(E[i, 2], above_canopy(E[i, 0], E[i, 1]))
E[k_end:, 2] = ndimage.gaussian_filter1d(E[k_end:, 2], 8, mode="nearest")
L = np.r_[0, np.cumsum(np.linalg.norm(np.diff(E, axis=0), axis=1))]
spd = np.interp(segE, np.arange(len(spd_ctrl)), spd_ctrl)
spd = ndimage.gaussian_filter1d(spd, 60)  # smooth speed changes
# integrate arc length with ease-in/out
dt = args.speed / args.fps
s_, svals = 0.0, []
ramp = 2.5  # seconds of ease
t_total_est = float(np.trapezoid(1.0 / np.maximum(spd, 0.5), L)) if hasattr(np, "trapezoid") else 60.0
t = 0.0
while s_ < L[-1] - 0.01:
    svals.append(s_)
    v = np.interp(s_, L, spd)
    ease = min(1.0, 0.1 + t / ramp, max(0.01, math.sqrt(max(L[-1] - s_, 0.0) / (0.5 * v * ramp + 1e-6))))
    s_ += v * ease * dt
    t += dt
svals = np.array(svals + [L[-1]] * int(2.0 * args.fps))  # 2 s hold at the end
eyes = np.c_[[np.interp(svals, L, E[:, k]) for k in range(3)]].T
tgts = np.c_[[np.interp(svals, L, T[:, k]) for k in range(3)]].T
d = tgts - eyes
hvec = d[:, :2].copy()
vel_h = np.gradient(eyes[:, :2], axis=0)
vn = np.linalg.norm(vel_h, axis=1, keepdims=True)
# close look-at points carry little heading information: lean on the travel direction there
hl = np.linalg.norm(hvec, axis=1, keepdims=True)
hvec = hvec + np.where(vn > 1e-4, vel_h / np.maximum(vn, 1e-9), 0) * np.maximum(0, 12.0 - hl)
# moving characters (spinosaurus crossing the route): pick the animation clock offset so it crosses ~4 s before the
# camera reaches the crossing, and swing the view onto its actual position while it is near
t_offset = 0.0
dt_f = args.speed / args.fps
for e in movers:
    tr = np.array(e["track"], float)
    k_c = int(np.argmin(np.linalg.norm(eyes[:, :2] - np.array(e["xy"])[None], axis=1) + 1e3 * (eyes[:, 2] > hs(*e["xy"]) + 5)))
    t_offset = (e["cross_t"][0] + 4.0 - k_c * dt_f) % tr[-1, 0]
    tl_ = (np.arange(len(eyes)) * dt_f + t_offset) % tr[-1, 0]
    pos = np.c_[np.interp(tl_, tr[:, 0], tr[:, 1]), np.interp(tl_, tr[:, 0], tr[:, 2])]
    tz = np.array([hs(*q_) for q_ in pos]) + 0.5 * e["height"]
    dv = np.c_[pos - eyes[:, :2], tz - eyes[:, 2]]
    dist = np.linalg.norm(dv[:, :2], axis=1)
    lowcam = eyes[:, 2] < np.array([hs(*q_) for q_ in eyes[:, :2]]) + 6
    w = np.where(lowcam, 0.9 * (1 - np.clip((dist - 12) / 28, 0, 1)), 0.0)
    vh = np.gradient(eyes[:, :2], axis=0)
    vh /= np.linalg.norm(vh, axis=1, keepdims=True) + 1e-9
    ahead = np.sum(vh * dv[:, :2] / (dist[:, None] + 1e-9), axis=1) > -0.3
    w = ndimage.gaussian_filter1d(w * ahead, 0.6 * args.fps)
    dn = d / (np.linalg.norm(d, axis=1, keepdims=True) + 1e-9)
    dvn = dv / (np.linalg.norm(dv, axis=1, keepdims=True) + 1e-9)
    d = ((1 - w[:, None]) * dn + w[:, None] * dvn) * 20.0
    hvec = d[:, :2].copy()
    print(f"[tour] {e['kind']}: camera reaches the crossing at {k_c * dt_f:.1f} s, clock offset {t_offset:.1f} s",
          flush=True)
# small characters (penguins, alligators): hold them in the centre of the frame while passing, so the zoom below
# can frame them tightly
for e in static_eggs:
    if e["height"] > 1.6:
        continue
    et = np.array([*e["xy"], e["z"] + 0.45 * e["height"]])
    dv = et[None] - eyes
    dist = np.linalg.norm(dv, axis=1)
    low = eyes[:, 2] < np.array([hs(x_, y_) for x_, y_ in eyes[:, :2]]) + 4.0
    dn = d / (np.linalg.norm(d, axis=1, keepdims=True) + 1e-9)
    dvn = dv / (dist[:, None] + 1e-9)
    ahead = np.sum(dn[:, :2] * dvn[:, :2], axis=1) > -0.2
    w = (1 - np.vectorize(sstep)(14.0, 24.0, dist)) * ahead * low
    w = np.clip(ndimage.gaussian_filter1d(w, 0.7 * args.fps), 0, 1)
    d = ((1 - w[:, None]) * dn + w[:, None] * dvn) * 20.0
    hvec = d[:, :2].copy()
yaw = np.zeros(len(d))
prev = math.atan2(hvec[0, 1], hvec[0, 0])
for i in range(len(d)):  # hold the previous heading whenever the horizontal direction is undefined
    if np.linalg.norm(hvec[i]) > 0.5:
        cand = math.atan2(hvec[i, 1], hvec[i, 0])
        prev = prev + (cand - prev + math.pi) % (2 * math.pi) - math.pi
    yaw[i] = prev
pitch = np.arctan2(d[:, 2], np.maximum(np.linalg.norm(d[:, :2], axis=1), 1.0))
pitch = np.clip(pitch, math.radians(-40), math.radians(20))


def rate_limit(x, max_deg_s):
    lim = math.radians(max_deg_s) / args.fps * args.speed
    y = x.copy()
    for _ in range(2):  # forward + backward pass -> symmetric, no lag
        for i in range(1, len(y)):
            y[i] = y[i - 1] + np.clip(y[i] - y[i - 1], -lim, lim)
        y = y[::-1]
    return y


yaw = ndimage.gaussian_filter1d(rate_limit(yaw, 45.0), 0.5 * args.fps, mode="nearest")
pitch = ndimage.gaussian_filter1d(rate_limit(pitch, 25.0), 0.5 * args.fps, mode="nearest")
fwd = np.c_[np.cos(pitch) * np.cos(yaw), np.cos(pitch) * np.sin(yaw), np.sin(pitch)]
frames = [(e, e + f * 20.0) for e, f in zip(eyes, fwd)]
# gentle zoom onto small characters (penguins, alligators, ...) while the camera is looking at them up close
focal = np.full(len(eyes), 14.0)
f_cap = np.full(len(eyes), 1e3)
for e in static_eggs:
    if e["height"] > 1.6:
        continue
    et = np.array([*e["xy"], e["z"] + 0.45 * e["height"]])
    dv = et[None] - eyes
    dist = np.linalg.norm(dv, axis=1)
    cosang = np.sum(dv * fwd, axis=1) / (dist + 1e-9)
    wz = np.clip((cosang - 0.93) / 0.05, 0, 1) * np.clip((26.0 - dist) / 8.0, 0, 1)
    # telephoto that makes the character about a quarter of the frame height (vertical aperture 15.29 mm)
    f_fill = np.clip(0.25 * dist * 15.29 / max(e["height"], 0.3), 14.0, 60.0)
    focal = np.maximum(focal, 14.0 + (f_fill - 14.0) * wz)
    # never zoom so far that the character leaves the middle of the frame (60 % of the half height)
    ang = np.arccos(np.clip(cosang, -1, 1))
    f_cap = np.where(wz > 0, np.minimum(f_cap, np.maximum(0.6 * 7.65 / np.maximum(np.tan(ang), 1e-3), 14.0)), f_cap)
    k_ = int(np.argmax(wz)) if wz.max() > 0 else int(np.argmin(dist))
    print(f"[tour] zoom on {e['kind']}: closest {dist.min():.1f} m, at best view {dist[k_]:.1f} m, "
          f"cos {cosang[k_]:.3f}", flush=True)
focal = ndimage.gaussian_filter1d(focal, 1.0 * args.fps, mode="nearest")
focal = np.minimum(focal, ndimage.minimum_filter1d(f_cap, int(0.5 * args.fps)))
focal = ndimage.gaussian_filter1d(focal, 0.4 * args.fps, mode="nearest")
print(f"[tour] max focal {focal.max():.0f} mm", flush=True)
print(f"[tour] {len(K)} spline control points, path {L[-1]:.0f} m, {len(frames)} frames "
      f"({len(frames)/args.fps:.1f} s)", flush=True)

if args.plan_only:
    from PIL import ImageDraw
    sc = 6
    N = int(2 * half * sc)
    g = (H - H.min()) / (np.ptp(H) + 1e-9)
    img = Image.fromarray((ndimage.zoom(g, N / H.shape[0], order=1)[:N, :N] * 160 + 40).astype(np.uint8)).convert("RGB")
    dr = ImageDraw.Draw(img)

    def px(x, y):
        return ((x + half) * sc, N - (y + half) * sc)
    if CT is not None:
        J, I = np.nonzero(CT > -100)
        for j, i in zip(J[::3], I[::3]):
            x_, y_ = px(i - half, j - half)
            dr.point((x_, y_), fill=(30, 110, 30))
    dr.line([px(*q_) for q_ in np.array(tp)], fill=(60, 60, 255), width=1)
    low = eyes[:, 2] - np.array([hs(*q_) for q_ in eyes[:, :2]]) < 6
    for i in range(1, len(eyes)):
        dr.line([px(*eyes[i - 1, :2]), px(*eyes[i, :2])], fill=(255, 40, 40) if low[i] else (255, 200, 0), width=2)
    for i in range(0, len(eyes), args.fps):   # view direction every second
        e0 = eyes[i, :2]
        dr.line([px(*e0), px(*(e0 + 4 * fwd[i, :2] / (np.linalg.norm(fwd[i, :2]) + 1e-9)))], fill=(255, 255, 255))
    for e in eggs:
        x_, y_ = px(*e["xy"])
        dr.ellipse([x_ - 5, y_ - 5, x_ + 5, y_ + 5], fill=(255, 0, 255))
        dr.text((x_ + 6, y_), e["kind"], fill=(255, 0, 255))
    img.save(f"{os.environ.get('PLAN_OUT', '/tmp')}/plan_{name}.png")
    raise SystemExit(0)
# ---------------------------------------------------------------- render
s = carb.settings.get_settings()
omni.usd.get_context().open_stage(f"{wdir}/{name}.usda")
for _ in range(30):
    app.update()
stage = omni.usd.get_context().get_stage()
rs = stage.GetRootLayer().customLayerData.get("renderSettings", {})
for k, v_ in rs.items():
    s.set("/" + k.replace(":", "/"), list(v_) if hasattr(v_, "__len__") and not isinstance(v_, str) else v_)
s.set("/rtx/post/aa/op", 3)
s.set("/rtx/post/dlss/execMode", 2)  # quality for the video
s.set("/app/asyncRendering", False)
s.set("/omni/replicator/captureOnPlay", False)

from omni.kit.viewport.utility import get_active_viewport  # noqa: E402
if get_active_viewport() is not None:
    get_active_viewport().updates_enabled = False  # only render the tour camera
cam = UsdGeom.Camera.Define(stage, "/Render/TourCam")
cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 3000.0))
cam.CreateFocalLengthAttr(14.0)
xf = UsdGeom.Xformable(cam.GetPrim())
mop = xf.AddTransformOp()
rp = rep.create.render_product("/Render/TourCam", (args.width, args.height))
rgb = rep.AnnotatorRegistry.get_annotator("rgb")
rgb.attach([rp])


def look_at(eye, target):
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*map(float, eye)), Gf.Vec3d(*map(float, target)), Gf.Vec3d(0, 0, 1))
    return m.GetInverse()


tmp = f"{wdir}/previews/_tour_frames"
os.makedirs(tmp, exist_ok=True)
mop.Set(look_at(*frames[0]))
for _ in range(200):  # shader compile / texture streaming warm-up
    app.update()
tl = omni.timeline.get_timeline_interface()
tcps = stage.GetTimeCodesPerSecond()
loop_s = (stage.GetEndTimeCode() - stage.GetStartTimeCode()) / tcps if stage.HasAuthoredTimeCodeRange() else 0.0
tl.play()
for i, (e, t) in enumerate(frames):
    if loop_s > 0:  # animation clock locked to the video clock (looping easter eggs / cloud shadows)
        tl.set_current_time(stage.GetStartTimeCode() / tcps + (i * args.speed / args.fps + t_offset) % loop_s)
    mop.Set(look_at(e, t))
    cam.GetFocalLengthAttr().Set(float(focal[i]))
    rep.orchestrator.step(rt_subframes=args.subframes, pause_timeline=False)
    Image.fromarray(np.asarray(rgb.get_data())[:, :, :3]).save(f"{tmp}/f_{i:05d}.jpg", quality=92)
    if i % 150 == 0:
        print(f"[tour] frame {i}/{len(frames)}", flush=True)
tl.stop()
num = name.split("_")[0].lstrip("w")
out = f"{wdir}/previews/world{num}_tour.mp4"
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(args.fps), "-i", f"{tmp}/f_%05d.jpg",
                "-c:v", "libx264", "-preset", "slow", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                out], check=True)
shutil.rmtree(tmp)
print(f"[tour] wrote {out} ({os.path.getsize(out)/1e6:.1f} MB)", flush=True)
app.close()
